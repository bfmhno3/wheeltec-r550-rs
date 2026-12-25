"""Generate urdf/ from the vendor's STEP assembly.

Run it inside FreeCAD's GUI (`just urdf`): only the GUI layer imports the colours.
"""

import math
import os
import sys
import tempfile
import traceback
from pathlib import Path

import FreeCAD as App
import ImportGui
import MeshPart

ROOT = Path(__file__).resolve().parents[1]
STEP = ROOT / "docs" / "vendor" / "r550-omni.stp"
URDF_DIR = ROOT / "urdf"
MESH_DIR = URDF_DIR / "meshes"

# Label prefix -> link. Every child of the assembly root needs one; deeper down, a matching
# label moves that part out of the link of its assembly.
PARTS = {
    "全向轮底板": "bottom_plate_link",
    "全向轮顶层板": "top_plate_link",
    "M3-50 支撑柱": "base_link",
    "组装_主控": "base_link",
    "STM32集成驱动主控": "controller_link",
    "拓展坞": "usb_hub_link",
    "电源开关": "power_switch_link",
    "组装_M10雷达": "lidar_link",
    "相机_奥比深度相机": "camera_link",
    "组装-ROS主控jetson nano": "computer_link",
    "组装_60mm全向轮": "base_link",
    "电机_": "motor",
    "60mm全向轮_包边": "wheel",
    "轴直径6mm_抱紧式联轴器": "wheel",
}
# The three wheel assemblies are copies; these meshes come from the front one and are shared.
SHARED = ("motor", "wheel")
# Largest distance (mm) and angle (rad) between a surface and its triangles.
LINEAR_DEFLECTION = 0.2
ANGULAR_DEFLECTION = 0.25
# Edges between triangles that meet at less than this angle are shaded smooth.
CREASE_COSINE = math.cos(math.radians(40.0))

# Heights and distances in metres. The origin of base_link is the CAD origin: the chassis
# centre at the underside of the bottom plate.
BASE_HEIGHT = 0.06457
AXLE_HEIGHT = -0.0343
WHEEL_DISTANCE = 0.10965
# Fixed joints from base_link.
FIXED_LINKS = {
    "bottom_plate_link": (0.0, 0.0, 0.0),
    "top_plate_link": (0.0, 0.0, 0.051),
    "controller_link": (-0.0555, 0.0, 0.07),
    "usb_hub_link": (-0.077, -0.014, 0.063),
    "power_switch_link": (-0.038, -0.0625, 0.052),
    "lidar_link": (0.005, 0.0, 0.0994),
    "camera_link": (0.10364, 0.0, 0.06625),
    "computer_link": (-0.04848, 0.0493, 0.0115),
}
# Wheel name and yaw of its joints. The x axis of the wheel and motor links points outwards.
WHEELS = (("a", 0.0), ("b", 2.0 * math.pi / 3.0), ("c", -2.0 * math.pi / 3.0))
# The front wheel and motor links have yaw 0, so their meshes can be used at every corner.
ORIGINS = {
    "base_link": (0.0, 0.0, 0.0),
    **dict.fromkeys(SHARED, (WHEEL_DISTANCE, 0.0, AXLE_HEIGHT)),
    **FIXED_LINKS,
}


def link_of(label):
    return next((link for prefix, link in PARTS.items() if label.startswith(prefix)), None)


def leaves(obj, parent, link):
    """Yields (link, feature, placement of its parent)."""
    link = link_of(obj.Label) or link
    if obj.isDerivedFrom("Part::Feature"):
        yield link, obj, parent
    elif obj.TypeId == "App::Part":
        placement = parent.multiply(obj.Placement)
        for child in obj.Group:
            yield from leaves(child, placement, link)
    else:
        raise ValueError(f"unexpected {obj.TypeId}: {obj.Label!r}")


def parts(document):
    """Yields (link, feature, placement of its parent) for everything that goes into a mesh."""
    roots = [o for o in document.Objects if o.TypeId == "App::Part" and not o.InList]
    if len(roots) != 1:
        raise ValueError(f"expected one assembly root, found {len(roots)}")
    front_wheels = 0
    for child in roots[0].Group:
        if link_of(child.Label) is None:
            raise ValueError(f"unknown part in the assembly: {child.Label!r}")
        front = child.Label.startswith("组装_60mm全向轮") and child.Placement.Base.y > 0
        front_wheels += front
        for link, feature, parent in leaves(child, roots[0].Placement, None):
            if front or link not in SHARED:
                yield link, feature, parent
    if front_wheels != 1:
        raise ValueError(f"expected one front wheel, found {front_wheels}")


def triangles(face, origin):
    """Triangles of one face in ROS axes, in metres, relative to `origin`.

    OpenCascade cannot mesh a few broken faces of the computer model; those yield nothing.
    """
    mesh = MeshPart.meshFromShape(
        Shape=face,
        LinearDeflection=LINEAR_DEFLECTION,
        AngularDeflection=ANGULAR_DEFLECTION,
        Relative=False,
    )
    points, facets = mesh.Topology
    # CAD: millimetres, +Y front. ROS: +X front, +Y left.
    points = [
        (
            round(p.y / 1000.0 - origin[0], 6),
            round(-p.x / 1000.0 - origin[1], 6),
            round(p.z / 1000.0 - origin[2], 6),
        )
        for p in points
    ]
    for facet in facets:
        yield tuple(points[i] for i in facet)


def collect(document):
    """Triangles grouped by (link, colour), and the areas of the faces left out."""
    buckets = {}
    unmeshed_mm2 = []
    for link, feature, parent in parts(document):
        shape = feature.Shape.copy()
        shape.Placement = parent.multiply(shape.Placement)
        faces = shape.Faces
        colors = feature.ViewObject.DiffuseColor
        if len(colors) == 1:
            colors = colors * len(faces)
        if len(colors) != len(faces):
            raise ValueError(f"{feature.Label!r}: {len(colors)} colours, {len(faces)} faces")
        for face, color in zip(faces, colors):
            key = (link, tuple(round(channel, 3) for channel in color[:3]))
            found = list(triangles(face, ORIGINS[link]))
            if not found:
                unmeshed_mm2.append(abs(face.Area))
            buckets.setdefault(key, []).extend(found)
    return buckets, unmeshed_mm2


def facet_normal(a, b, c):
    """Unit normal of a triangle, `None` if it has no area."""
    u = [b[i] - a[i] for i in range(3)]
    v = [c[i] - a[i] for i in range(3)]
    normal = (
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    )
    length = math.hypot(*normal)
    return tuple(n / length for n in normal) if length > 1e-14 else None


def corner_angle(at, b, c):
    u = [b[i] - at[i] for i in range(3)]
    v = [c[i] - at[i] for i in range(3)]
    cosine = sum(x * y for x, y in zip(u, v)) / (math.hypot(*u) * math.hypot(*v))
    return math.acos(max(-1.0, min(1.0, cosine)))


def smooth(found):
    """Shared vertices (position + normal) and indices, smooth across all but sharp edges."""
    facets = []
    around = {}
    for triangle in found:
        normal = facet_normal(*triangle)
        if normal is None:
            continue
        facets.append((triangle, normal))
        for i, point in enumerate(triangle):
            angle = corner_angle(point, triangle[i - 2], triangle[i - 1])
            around.setdefault(point, []).append((normal, angle))
    vertices = {}
    indices = []
    for triangle, normal in facets:
        for point in triangle:
            total = [0.0, 0.0, 0.0]
            for other, angle in around[point]:
                if sum(x * y for x, y in zip(normal, other)) > CREASE_COSINE:
                    for i in range(3):
                        total[i] += other[i] * angle
            length = math.hypot(*total)
            vertex = (point, tuple(round(t / length, 4) for t in total))
            indices.append(vertices.setdefault(vertex, len(vertices)))
    return list(vertices), indices


def linear(channel):
    """The CAD colours are sRGB; Rerun reads COLLADA colours as linear."""
    return channel / 12.92 if channel <= 0.04045 else ((channel + 0.055) / 1.055) ** 2.4


def source(name, vectors):
    """A COLLADA source of 3D vectors."""
    values = " ".join(f"{value:.6g}" for vector in vectors for value in vector)
    params = "".join(f'<param name="{axis}" type="float"/>' for axis in "XYZ")
    return (
        f'<source id="{name}">'
        f'<float_array id="{name}-array" count="{3 * len(vectors)}">{values}</float_array>'
        f'<technique_common><accessor source="#{name}-array" count="{len(vectors)}" stride="3">'
        f"{params}</accessor></technique_common></source>"
    )


def collada(primitives):
    """A Z-up COLLADA document of (colour, vertices, indices) primitives.

    Not glTF: that format is Y-up, which RViz applies and Rerun does not.
    """
    effects, materials, geometries, instances = [], [], [], []
    for i, (color, vertices, indices) in enumerate(primitives):
        rgba = " ".join(f"{linear(c):.6f}" for c in color)
        effects.append(
            f'<effect id="effect{i}"><profile_COMMON><technique sid="common"><lambert>'
            f"<diffuse><color>{rgba} 1</color></diffuse>"
            "</lambert></technique></profile_COMMON></effect>"
        )
        # Rerun looks the material up by the symbol of the triangles, so it must equal the id.
        materials.append(
            f'<material id="material{i}"><instance_effect url="#effect{i}"/></material>'
        )
        geometries.append(
            f'<geometry id="geometry{i}"><mesh>'
            + source(f"positions{i}", [position for position, _ in vertices])
            + source(f"normals{i}", [normal for _, normal in vertices])
            + f'<vertices id="vertices{i}">'
            f'<input semantic="POSITION" source="#positions{i}"/></vertices>'
            f'<triangles material="material{i}" count="{len(indices) // 3}">'
            f'<input semantic="VERTEX" source="#vertices{i}" offset="0"/>'
            f'<input semantic="NORMAL" source="#normals{i}" offset="0"/>'
            f"<p>{' '.join(map(str, indices))}</p></triangles></mesh></geometry>"
        )
        instances.append(
            f'<instance_geometry url="#geometry{i}"><bind_material><technique_common>'
            f'<instance_material symbol="material{i}" target="#material{i}"/>'
            "</technique_common></bind_material></instance_geometry>"
        )
    return "\n".join(
        [
            '<?xml version="1.0" encoding="utf-8"?>',
            '<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">',
            # Fixed dates, so that regenerating an unchanged model changes nothing.
            "<asset><created>1970-01-01T00:00:00Z</created>"
            "<modified>1970-01-01T00:00:00Z</modified>"
            '<unit meter="1" name="meter"/><up_axis>Z_UP</up_axis></asset>',
            "<library_effects>",
            *effects,
            "</library_effects>",
            "<library_materials>",
            *materials,
            "</library_materials>",
            "<library_geometries>",
            *geometries,
            "</library_geometries>",
            '<library_visual_scenes><visual_scene id="scene"><node id="model">',
            *instances,
            "</node></visual_scene></library_visual_scenes>",
            '<scene><instance_visual_scene url="#scene"/></scene>',
            "</COLLADA>",
            "",
        ]
    )


def write_meshes(buckets):
    """Writes one COLLADA file per link and returns the number of triangles."""
    MESH_DIR.mkdir(parents=True, exist_ok=True)
    for old in MESH_DIR.iterdir():
        old.unlink()
    links = {}
    count = 0
    for (link, color), found in sorted(buckets.items()):
        vertices, indices = smooth(found)
        if indices:
            links.setdefault(link, []).append((color, vertices, indices))
            count += len(indices) // 3
    for link, primitives in links.items():
        (MESH_DIR / f"{link}.dae").write_text(collada(primitives), encoding="utf-8")
    return count


def number(value):
    return f"{round(value, 6) + 0.0:g}"


def vector(values):
    return " ".join(number(v) for v in values)


def link_xml(name, mesh=None):
    """The colours are in the mesh, so the visual has no material."""
    if mesh is None:
        return [f'  <link name="{name}"/>']
    return [
        f'  <link name="{name}">',
        f'    <visual name="{name}">',
        "      <geometry>",
        f'        <mesh filename="meshes/{mesh}.dae"/>',
        "      </geometry>",
        "    </visual>",
        "  </link>",
    ]


def joint_xml(name, kind, parent, child, xyz, yaw=0.0, axis=None):
    lines = [
        f'  <joint name="{name}" type="{kind}">',
        f'    <parent link="{parent}"/>',
        f'    <child link="{child}"/>',
        f'    <origin xyz="{vector(xyz)}" rpy="{vector((0.0, 0.0, yaw))}"/>',
    ]
    if axis:
        lines.append(f'    <axis xyz="{vector(axis)}"/>')
    return [*lines, "  </joint>"]


def urdf():
    lines = [
        '<?xml version="1.0"?>',
        "<!-- Generated by tools/step_to_urdf.py; do not edit. -->",
        '<robot name="r550">',
        *link_xml("base_footprint"),
        *joint_xml(
            "base_joint", "fixed", "base_footprint", "base_link", (0.0, 0.0, BASE_HEIGHT)
        ),
        *link_xml("base_link", "base_link"),
    ]
    for name, xyz in FIXED_LINKS.items():
        lines += joint_xml(
            name.replace("_link", "_joint"), "fixed", "base_link", name, xyz
        )
        lines += link_xml(name, name)
    for wheel, yaw in WHEELS:
        xyz = (
            WHEEL_DISTANCE * math.cos(yaw),
            WHEEL_DISTANCE * math.sin(yaw),
            AXLE_HEIGHT,
        )
        # Positive rotation in the firmware is about the axis that points inwards.
        lines += joint_xml(
            f"wheel_{wheel}_joint",
            "continuous",
            "base_link",
            f"wheel_{wheel}_link",
            xyz,
            yaw,
            (-1.0, 0.0, 0.0),
        )
        lines += link_xml(f"wheel_{wheel}_link", "wheel")
        lines += joint_xml(
            f"motor_{wheel}_joint", "fixed", "base_link", f"motor_{wheel}_link", xyz, yaw
        )
        lines += link_xml(f"motor_{wheel}_link", "motor")
    return "\n".join([*lines, "</robot>", ""])


def main():
    if not STEP.is_file():
        raise FileNotFoundError(f"{STEP} is missing; it is not part of the repository")
    with tempfile.TemporaryDirectory() as directory:
        # The names are GBK, which the importer would turn into mojibake.
        utf8 = Path(directory) / "assembly.stp"
        utf8.write_text(STEP.read_bytes().decode("gbk", errors="ignore"), encoding="utf-8")
        document = App.newDocument()
        ImportGui.insert(str(utf8), document.Name)
    buckets, unmeshed_mm2 = collect(document)
    count = write_meshes(buckets)
    (URDF_DIR / "r550.urdf").write_text(urdf(), encoding="utf-8")
    print(
        f"urdf/: {count} triangles, {len(unmeshed_mm2)} faces without a mesh "
        f"({sum(unmeshed_mm2):.0f} mm²)",
        file=sys.__stderr__,
    )


status = 1
try:
    main()
    status = 0
except BaseException:
    traceback.print_exc(file=sys.__stderr__)
finally:
    sys.__stderr__.flush()
    # FreeCAD would otherwise stay open.
    os._exit(status)
