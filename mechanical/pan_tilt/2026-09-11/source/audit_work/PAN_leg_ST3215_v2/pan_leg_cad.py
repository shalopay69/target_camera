"""Parametric PAN servo leg approved for the ST3215 side mounts.

Coordinate system:
    X -- along the 100 mm crossbar
    Y -- outward from the servo
    Z -- upward from the table
"""

from pathlib import Path

import cadquery as cq
from cadquery import exporters


PARAMS = {
    "crossbar_length": 100.0,
    "crossbar_width": 10.0,
    "stem_length": 40.0,
    "stem_width": 10.0,
    "sole_thickness": 5.0,
    "sole_corner_radius": 3.0,
    "mount_pad_width": 20.0,
    "mount_pad_height": 20.0,
    "mount_pad_thickness": 3.0,
    "wall_top_thickness": 5.0,
    "wall_bottom_width": 40.0,
    "wall_bottom_thickness": 10.0,
    "pad_transition_height": 2.0,
    "transition_radius": 2.0,
    "hole_diameter": 3.2,
    "hole_spacing": 10.0,
    "servo_bottom_clearance": 15.0,
    # Recovered from the original Left/Right Mount STL assembly coordinates.
    "servo_rear_reference_x": 9.25,
    "hole_group_original_x": -6.85,
}


def mounting_group_height() -> float:
    """Height of the 10 x 10 mm hole-pattern centre above the table."""
    p = PARAMS
    return (
        p["servo_bottom_clearance"]
        + p["servo_rear_reference_x"]
        - p["hole_group_original_x"]
    )


def _rounded_t_sole() -> cq.Workplane:
    p = PARAMS
    half_crossbar = p["crossbar_length"] / 2.0
    half_stem = p["stem_width"] / 2.0
    crossbar_width = p["crossbar_width"]
    overall_y = crossbar_width + p["stem_length"]

    outline = [
        (-half_crossbar, 0.0),
        (half_crossbar, 0.0),
        (half_crossbar, crossbar_width),
        (half_stem, crossbar_width),
        (half_stem, overall_y),
        (-half_stem, overall_y),
        (-half_stem, crossbar_width),
        (-half_crossbar, crossbar_width),
    ]

    sole = cq.Workplane("XY").polyline(outline).close().extrude(
        p["sole_thickness"]
    )
    return sole.edges("|Z").fillet(p["sole_corner_radius"])


def _tapered_wall() -> cq.Workplane:
    p = PARAMS
    group_z = mounting_group_height()
    pad_bottom_z = group_z - p["mount_pad_height"] / 2.0
    loft_height = (
        pad_bottom_z
        - p["sole_thickness"]
        - p["pad_transition_height"]
    )

    return (
        cq.Workplane("XY", origin=(0.0, 0.0, p["sole_thickness"]))
        .center(0.0, p["wall_bottom_thickness"] / 2.0)
        .rect(p["wall_bottom_width"], p["wall_bottom_thickness"])
        .workplane(offset=loft_height)
        .center(
            0.0,
            (
                p["wall_top_thickness"]
                - p["wall_bottom_thickness"]
            )
            / 2.0,
        )
        .rect(p["mount_pad_width"], p["wall_top_thickness"])
        .loft(combine=True)
    )


def _pad_transition() -> cq.Workplane:
    """Taper the 5 mm structural wall to the 3 mm screw pad."""
    p = PARAMS
    group_z = mounting_group_height()
    pad_bottom_z = group_z - p["mount_pad_height"] / 2.0
    transition_bottom_z = pad_bottom_z - p["pad_transition_height"]

    return (
        cq.Workplane("XY", origin=(0.0, 0.0, transition_bottom_z))
        .center(0.0, p["wall_top_thickness"] / 2.0)
        .rect(p["mount_pad_width"], p["wall_top_thickness"])
        .workplane(offset=p["pad_transition_height"])
        .center(
            0.0,
            (
                p["mount_pad_thickness"]
                - p["wall_top_thickness"]
            )
            / 2.0,
        )
        .rect(p["mount_pad_width"], p["mount_pad_thickness"])
        .loft(combine=True)
    )


def _mounting_pad() -> cq.Workplane:
    p = PARAMS
    group_z = mounting_group_height()
    pad = cq.Workplane("XY").box(
        p["mount_pad_width"],
        p["mount_pad_thickness"],
        p["mount_pad_height"],
    )
    return pad.translate(
        (0.0, p["mount_pad_thickness"] / 2.0, group_z)
    )


def _cut_mounting_holes(model: cq.Workplane) -> cq.Workplane:
    p = PARAMS
    group_z = mounting_group_height()
    half_spacing = p["hole_spacing"] / 2.0
    radius = p["hole_diameter"] / 2.0

    result = model
    for x in (-half_spacing, half_spacing):
        for z in (group_z - half_spacing, group_z + half_spacing):
            cutter = cq.Solid.makeCylinder(
                radius,
                p["mount_pad_thickness"] + 2.0,
                cq.Vector(x, -1.0, z),
                cq.Vector(0.0, 1.0, 0.0),
            )
            result = result.cut(cutter)
    return result


def _round_wall_to_sole(model: cq.Workplane) -> cq.Workplane:
    """Add the approved R2 stress-relief blend at the wall base."""
    p = PARAMS
    transition_edges = []
    for edge in model.edges().vals():
        centre = edge.Center()
        if (
            edge.geomType() == "LINE"
            and abs(centre.z - p["sole_thickness"]) < 0.01
            and abs(centre.y - p["crossbar_width"]) < 0.01
            and abs(centre.x) > p["stem_width"] / 2.0
            and abs(centre.x) < p["wall_bottom_width"] / 2.0
        ):
            transition_edges.append(edge)

    if len(transition_edges) != 2:
        raise RuntimeError(
            "Expected two wall-to-sole transition edges, found "
            f"{len(transition_edges)}"
        )
    return model.newObject(transition_edges).fillet(p["transition_radius"])


def build_pan_leg() -> cq.Workplane:
    """Build one printable leg as a single watertight solid."""
    model = (
        _rounded_t_sole()
        .union(_tapered_wall())
        .union(_pad_transition())
        .union(_mounting_pad())
    )
    model = _round_wall_to_sole(model)
    return _cut_mounting_holes(model)


def export_model(output_dir: Path) -> tuple[Path, Path]:
    """Export STEP for Onshape and STL for slicing/printing."""
    output_dir.mkdir(parents=True, exist_ok=True)
    model = build_pan_leg()
    step_path = output_dir / "PAN_leg_ST3215.step"
    stl_path = output_dir / "PAN_leg_ST3215.stl"
    exporters.export(model, str(step_path))
    exporters.export(
        model,
        str(stl_path),
        tolerance=0.02,
        angularTolerance=0.1,
    )
    return step_path, stl_path


if __name__ == "__main__":
    export_model(Path(__file__).resolve().parent / "exports")
