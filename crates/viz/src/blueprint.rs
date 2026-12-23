//! The viewer layout: the robot and the log on the left, curves and state lanes on the right.

use rerun::blueprint::{
    Blueprint, ContainerLike, Grid, Horizontal, Spatial3DView, StateTimelineView, Tabs,
    TextLogView, TimePanel, TimeSeriesView, Vertical,
};

use crate::telemetry::TIMELINE;

/// A tab of plots, each given by its title and entity subtree.
fn tab(name: &str, plots: &[(&str, &str)]) -> ContainerLike {
    let views = plots
        .iter()
        .map(|&(title, origin)| TimeSeriesView::new(title).with_origin(origin).into());
    Grid::new(views).with_name(name).into()
}

pub fn blueprint() -> Blueprint {
    let scene = Vertical::new([
        Spatial3DView::new("Robot")
            .with_origin("/")
            .with_contents(["/r550/**", "/world/**", "/tf/**"])
            .into(),
        TextLogView::new("Log").with_origin("log").into(),
    ])
    .with_row_shares([3.0, 1.0]);

    let plots = Tabs::new([
        tab(
            "Drive",
            &[
                ("Wheel A (m/s)", "plots/wheel/a"),
                ("Wheel B (m/s)", "plots/wheel/b"),
                ("Wheel C (m/s)", "plots/wheel/c"),
                ("Wheel error (m/s)", "plots/wheel_error"),
                ("Duty (%)", "plots/duty"),
            ],
        ),
        tab(
            "Motion",
            &[
                ("vx (m/s)", "plots/velocity/vx"),
                ("vy (m/s)", "plots/velocity/vy"),
                ("wz (rad/s)", "plots/velocity/wz"),
                ("Yaw (deg)", "plots/attitude/yaw"),
                ("Pose (m)", "plots/pose"),
            ],
        ),
        tab(
            "IMU",
            &[
                ("Angular rate (rad/s)", "plots/imu/gyro"),
                ("Acceleration (m/s²)", "plots/imu/accel"),
                ("Tilt (deg)", "plots/attitude/tilt"),
            ],
        ),
        tab(
            "Inputs",
            &[
                ("PS2 sticks", "plots/inputs/sticks"),
                ("RC channels (µs)", "plots/inputs/rc"),
                ("Speed limit (mm/s)", "plots/settings/speed_limit"),
                ("Gains", "plots/settings/gains"),
            ],
        ),
        tab(
            "System",
            &[
                ("Battery (V)", "plots/battery"),
                ("Encoder counts", "plots/encoder"),
                ("Link", "plots/link"),
            ],
        ),
    ]);
    let curves = Vertical::new([
        plots.into(),
        StateTimelineView::new("State").with_origin("state").into(),
    ])
    .with_row_shares([3.0, 1.0]);

    Blueprint::new(Horizontal::new([scene.into(), curves.into()]).with_column_shares([2.0, 3.0]))
        .with_time_panel(TimePanel::new().with_timeline(TIMELINE))
}
