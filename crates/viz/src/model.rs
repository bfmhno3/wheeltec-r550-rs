//! The 3D scene: the robot model, its motion through `odom`, and what is drawn around it.
//!
//! Rerun does not connect named frames to entity paths, so every spatial entity carries an
//! explicit `CoordinateFrame`.

use std::f64::consts::TAU;
use std::path::Path;

use anyhow::Context as _;
use r550_core::kinematics::{BodyVelocity, COUNTS_PER_WHEEL_REV};
use r550_core::motion::{MotionCommand, SpinMode};
use r550_core::protocol::StateReport;
use rerun::external::re_importer::UrdfTree;
use rerun::external::urdf_rs::Joint;
use rerun::{
    Arrows3D, CoordinateFrame, LineStrips3D, RecordingStream, Transform3D, TransformAxes3D,
    ViewCoordinates,
};

const WHEEL_JOINTS: [&str; 3] = ["wheel_a_joint", "wheel_b_joint", "wheel_c_joint"];
/// The IMU axes float this far above the odometry position, clear of the model.
const IMU_HEIGHT_M: f32 = 0.30;
const VELOCITY_HEIGHT_M: f32 = 0.25;
/// Arrow metres per m/s and per m/s².
const VELOCITY_SCALE: f32 = 0.5;
const ACCEL_SCALE: f32 = 0.02;
const TRAIL_STEP_M: f32 = 0.01;
/// Only the newest strip is logged again, so its length bounds the memory per point.
const TRAIL_STRIP_POINTS: usize = 100;

const VELOCITY_MEASURED: &str = "world/velocity/measured";
const VELOCITY_COMMAND: &str = "world/velocity/command";

pub struct Scene {
    rec: RecordingStream,
    tree: UrdfTree,
    wheels: [Joint; 3],
    trail: Vec<[f32; 3]>,
    strip: u32,
    command_shown: bool,
}

impl Scene {
    pub fn new(rec: RecordingStream, urdf: &Path) -> anyhow::Result<Self> {
        let tree = UrdfTree::from_file_path(urdf, None)
            .with_context(|| format!("cannot load {}", urdf.display()))?;
        let mut wheels = Vec::with_capacity(WHEEL_JOINTS.len());
        for name in WHEEL_JOINTS {
            let joint = tree
                .get_joint_by_name(name)
                .with_context(|| format!("{} has no joint {name}", urdf.display()))?;
            wheels.push(joint.clone());
        }
        let wheels = wheels.try_into().expect("one joint per name");

        rec.log_file_from_path(urdf, None, true)?;
        rec.log_static("/", &ViewCoordinates::FLU())?;
        rec.log_static("/", &CoordinateFrame::new("odom"))?;
        rec.log_static("world/imu_axes", &CoordinateFrame::new("imu"))?;
        rec.log_static("world/imu_axes", &TransformAxes3D::new(0.1))?;
        rec.log_static("world/imu_accel", &CoordinateFrame::new("imu"))?;
        for entity in [VELOCITY_MEASURED, VELOCITY_COMMAND] {
            rec.log_static(entity, &CoordinateFrame::new("base_footprint"))?;
        }

        let scene = Self {
            rec,
            tree,
            wheels,
            trail: Vec::with_capacity(TRAIL_STRIP_POINTS),
            strip: 0,
            command_shown: false,
        };
        scene.place_strip()?;
        Ok(scene)
    }

    /// Starts a new strip of the odometry trail, for when the robot's pose jumps.
    pub fn restart_trail(&mut self) -> anyhow::Result<()> {
        self.trail.clear();
        self.strip += 1;
        self.place_strip()
    }

    pub fn state(&mut self, state: &StateReport) -> anyhow::Result<()> {
        let odometry = state.odometry;
        let (sin, cos) = (odometry.yaw_rad / 2.0).sin_cos();
        self.rec.log(
            "tf/base",
            &Transform3D::from_translation([odometry.x_m, odometry.y_m, 0.0])
                .with_quaternion(rerun::Quaternion::from_xyzw([0.0, 0.0, sin, cos]))
                .with_parent_frame("odom")
                .with_child_frame("base_footprint"),
        )?;
        let entities = ["tf/wheel_a", "tf/wheel_b", "tf/wheel_c"];
        for ((entity, joint), counts) in entities.into_iter().zip(&self.wheels).zip(odometry.counts)
        {
            let angle = f64::from(counts) / f64::from(COUNTS_PER_WHEEL_REV) * TAU;
            let transform = self.tree.compute_joint_transform(joint, angle, false)?;
            self.rec.log(entity, &transform)?;
        }

        let [w, x, y, z] = state.quaternion;
        self.rec.log(
            "tf/imu",
            &Transform3D::from_translation([odometry.x_m, odometry.y_m, IMU_HEIGHT_M])
                .with_quaternion(rerun::Quaternion::from_xyzw([x, y, z, w]))
                .with_parent_frame("odom")
                .with_child_frame("imu"),
        )?;
        self.rec.log(
            "world/imu_accel",
            &Arrows3D::from_vectors([state.accel_m_s2.map(|a| a * ACCEL_SCALE)]),
        )?;
        self.velocity_arrow(VELOCITY_MEASURED, state.velocity)?;
        self.extend_trail(odometry.x_m, odometry.y_m)
    }

    pub fn command(&mut self, command: Option<MotionCommand>) -> anyhow::Result<()> {
        // In spin mode the command is relative to the heading, not to the body.
        match command.filter(|command| command.spin == SpinMode::Off) {
            Some(command) => {
                self.command_shown = true;
                self.velocity_arrow(VELOCITY_COMMAND, command.velocity)?;
            }
            None if self.command_shown => {
                self.command_shown = false;
                self.rec.log(VELOCITY_COMMAND, &Arrows3D::clear_fields())?;
            }
            None => {}
        }
        Ok(())
    }

    fn velocity_arrow(&self, entity: &str, velocity: BodyVelocity) -> anyhow::Result<()> {
        let vector = [
            velocity.vx_m_s * VELOCITY_SCALE,
            velocity.vy_m_s * VELOCITY_SCALE,
            0.0,
        ];
        self.rec.log(
            entity,
            &Arrows3D::from_vectors([vector]).with_origins([[0.0, 0.0, VELOCITY_HEIGHT_M]]),
        )?;
        Ok(())
    }

    fn strip_path(&self) -> String {
        format!("world/path/{}", self.strip)
    }

    fn place_strip(&self) -> anyhow::Result<()> {
        self.rec
            .log_static(self.strip_path(), &CoordinateFrame::new("odom"))?;
        Ok(())
    }

    fn extend_trail(&mut self, x_m: f32, y_m: f32) -> anyhow::Result<()> {
        if let Some(&[last_x, last_y, _]) = self.trail.last() {
            if (x_m - last_x).hypot(y_m - last_y) < TRAIL_STEP_M {
                return Ok(());
            }
            if self.trail.len() >= TRAIL_STRIP_POINTS {
                let last = [last_x, last_y, 0.0];
                self.restart_trail()?;
                self.trail.push(last);
            }
        }
        self.trail.push([x_m, y_m, 0.0]);
        self.rec.log(
            self.strip_path(),
            &LineStrips3D::new([self.trail.as_slice()]),
        )?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use std::path::Path;

    use r550_core::kinematics::{BASE_RADIUS_M, inverse};
    use rerun::external::urdf_rs::{self, Geometry, Robot};

    use super::*;

    const URDF: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../urdf/r550.urdf");

    fn robot() -> Robot {
        urdf_rs::read_file(URDF).unwrap()
    }

    /// Catches swapped wheels and reversed rotation.
    #[test]
    fn wheel_joints_match_the_kinematics() {
        let robot = robot();
        let along = |vx_m_s, vy_m_s| {
            inverse(BodyVelocity {
                vx_m_s,
                vy_m_s,
                wz_rad_s: 0.0,
            })
        };
        let (x, y) = (along(1.0, 0.0), along(0.0, 1.0));
        for (i, name) in WHEEL_JOINTS.into_iter().enumerate() {
            let joint = robot.joints.iter().find(|j| j.name == name).unwrap();
            let [px, py, _] = joint.origin.xyz.0;
            let distance = px.hypot(py) as f32;
            assert!(
                (distance - BASE_RADIUS_M).abs() < 0.002,
                "{name}: {distance}"
            );
            // The axis in the base frame; the joint origin only turns it about z.
            let (sin, cos) = joint.origin.rpy.0[2].sin_cos();
            let [ax, ay, az] = joint.axis.xyz.0;
            let axis = [cos * ax - sin * ay, sin * ax + cos * ay];
            // The rim moves the robot along axis × z.
            let drive = [axis[1] as f32, -axis[0] as f32];
            assert_eq!(az, 0.0, "{name}");
            assert!((drive[0] - x[i]).abs() < 1e-3, "{name}: {drive:?}");
            assert!((drive[1] - y[i]).abs() < 1e-3, "{name}: {drive:?}");
        }
    }

    #[test]
    fn every_mesh_of_the_model_exists() {
        let robot = robot();
        let directory = Path::new(URDF).parent().unwrap();
        let meshes: Vec<_> = robot
            .links
            .iter()
            .flat_map(|link| &link.visual)
            .filter_map(|visual| match &visual.geometry {
                Geometry::Mesh { filename, .. } => Some(directory.join(filename)),
                _ => None,
            })
            .collect();
        assert!(!meshes.is_empty());
        for mesh in meshes {
            let size = std::fs::metadata(&mesh).map(|m| m.len()).unwrap_or(0);
            assert!(size > 0, "{}", mesh.display());
        }
    }
}
