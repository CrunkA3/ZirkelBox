"""
Compass case model using CadQuery.
Dimensions are in millimetres. Adjust as needed.
"""

# Pylint: these dimension variables intentionally use descriptive lower-case names.
# pylint: disable=invalid-name

import math
from pathlib import Path

import cadquery as cq
from cadquery import Vector
from ocp_vscode import show

# Dimensions are in millimetres. Adjust these to the actual compass if needed.
case_length = 190.0
case_width = 43.0
case_depth = 26.0
case_corner_radius = 6.0
wall = 3.0
bottom_thickness = 3.0
transition_height = 8.0
neck_height = 10.0
neck_outer_diameter = case_depth
neck_inner_diameter = neck_outer_diameter - 2 * wall
rod_height = case_length - 68.0
rod_clearance = 3.5
holder_clearance = 14.5

main_thread_pitch = 3.5
main_thread_edge_margin = 1.0
main_thread_turns = (neck_height - 2 * main_thread_edge_margin) / main_thread_pitch
main_thread_start = case_length - neck_height + main_thread_edge_margin
thread_clearance = 0.45
cap_roof = 3.0
cap_wall = 3.2

lead_pod_diameter = 25.0
lead_pod_height = 10.0
lead_pocket_diameter = 18.0
lead_pocket_floor = 1.5
lead_thread_pitch = 3.0
lead_thread_edge_margin = 0.8
lead_thread_turns = (lead_pod_height - 2 * lead_thread_edge_margin) / lead_thread_pitch
lead_thread_start = case_length + cap_roof + lead_thread_edge_margin
lead_cap_roof = 2.0
lead_cap_wall = 4

oval_length = case_length - transition_height - neck_height
neck_start = oval_length + transition_height
inner_width = case_width - 2 * wall
inner_depth = case_depth - 2 * wall
neck_radius = neck_outer_diameter / 2
neck_inner_radius = neck_inner_diameter / 2


def helical_thread(radius, z_start, pitch, turns, profile_points):
    """Generate a helical thread.

    Parameters:
        radius (float): Radius of the thread.
        z_start (float): Starting Z position of the thread.
        pitch (float): Pitch of the thread.
        turns (float): Number of turns.
        profile_points (list): List of (x, y) points defining the thread profile.

    Returns:
        cadquery.Solid: The generated helical thread as a CadQuery solid.
    """
    segment_count = max(48, int(turns * 96))
    path_points = [
        Vector(
            radius * math.cos(2 * math.pi * turns * i / segment_count),
            radius * math.sin(2 * math.pi * turns * i / segment_count),
            z_start + pitch * turns * i / segment_count,
        )
        for i in range(segment_count + 1)
    ]
    path = cq.Wire.assembleEdges([cq.Edge.makeSpline(path_points)])
    tangent = Vector(0, radius, pitch / (2 * math.pi))
    plane = cq.Plane(
        origin=path_points[0],
        xDir=Vector(1, 0, 0),
        normal=tangent,
    )
    profile = cq.Workplane(plane).polyline(profile_points).close()
    return profile.sweep(path, isFrenet=True).val()


def add_grip_ribs(shape, radius, z_start, height, count, rib_radius):
    """Add grip ribs to a cylindrical shape.

    Parameters:
        shape (cadquery.Solid): The base shape to add ribs to.
        radius (float): Radius of the cylinder where ribs are added.
        z_start (float): Starting Z position of the ribs.
        height (float): Height of each rib.
        count (int): Number of ribs to add.
        rib_radius (float): Radius of each rib.

    Returns:
        cadquery.Solid: The shape with added grip ribs.
    """
    for index in range(count):
        angle = 2 * math.pi * index / count
        rib = cq.Solid.makeCylinder(
            rib_radius,
            height,
            Vector(radius * math.cos(angle), radius * math.sin(angle), z_start),
            Vector(0, 0, 1),
        )
        shape = shape.union(rib)
    return shape


case_base_sketch = (
    cq.Sketch().rect(case_width, case_depth).vertices().fillet(case_corner_radius)
)
case_base_sketch_inner = (
    cq.Sketch()
    .rect(case_width - bottom_thickness, case_depth - bottom_thickness)
    .vertices()
    .fillet(case_corner_radius)
)
case_neck_sketch = cq.Sketch().circle(neck_radius)
case_neck_sketch_inner = cq.Sketch().circle(neck_inner_radius)

lower_transition = (
    cq.Workplane("XY")
    .placeSketch(case_neck_sketch, case_base_sketch.moved(z=rod_height))
    .loft()
)
oval_body = (
    cq.Workplane("XY")
    .workplane(offset=rod_height)
    .placeSketch(case_base_sketch)
    .extrude(oval_length - rod_height)
)
outer_transition = (
    cq.Workplane("XY")
    .workplane(offset=oval_length)
    .placeSketch(case_base_sketch, case_neck_sketch.moved(z=transition_height))
    .loft(combine=True)
)
round_neck = (
    cq.Workplane("XY")
    .workplane(offset=neck_start)
    .circle(neck_radius)
    .extrude(neck_height)
)
case_body = lower_transition.union(oval_body).union(outer_transition).union(round_neck)

inner_lower_transition = (
    cq.Workplane("XY")
    .placeSketch(
        case_neck_sketch_inner.moved(z=bottom_thickness),
        case_base_sketch_inner.moved(z=rod_height),
    )
    .loft()
)

inner_cavity = (
    cq.Workplane("XY")
    .workplane(offset=rod_height)
    .placeSketch(case_base_sketch_inner)
    .extrude(oval_length - rod_height)
)
inner_transition = (
    cq.Workplane("XY")
    .workplane(offset=oval_length)
    .placeSketch(
        case_base_sketch_inner, case_neck_sketch_inner.moved(z=transition_height)
    )
    .loft(combine=True)
)
neck_bore = (
    cq.Workplane("XY")
    .workplane(offset=neck_start)
    .circle(neck_inner_radius)
    .extrude(neck_height + 1)
)
case_body = (
    case_body.cut(inner_lower_transition)
    .cut(inner_cavity)
    .cut(inner_transition)
    .cut(neck_bore)
)

rod_bore = cq.Solid.makeCylinder(
    rod_clearance / 2,
    case_width + 2,
    Vector(-case_width / 2 - 1, 0, rod_height),
    Vector(1, 0, 0),
)
case_body = case_body.cut(rod_bore)

male_thread = helical_thread(
    neck_radius,
    main_thread_start,
    main_thread_pitch,
    main_thread_turns,
    [(-1.5, -1.0), (1.2, -0.5), (1.2, 0.5), (-1.5, 1.0)],
)
case_body = case_body.union(male_thread)

# The entry slot tapers from holder clearance to the threaded-rod clearance.
access_slots = (
    cq.Workplane("XY")
    .workplane(offset=rod_height)
    .rect(case_width + 2, rod_clearance)
    .workplane(offset=case_length - rod_height)
    .rect(case_width + 2, holder_clearance)
    .loft(combine=True)
)
case_body = case_body.cut(access_slots)

main_cap_bottom = main_thread_start - 1.0
main_cap_top = case_length + cap_roof
main_cap_outer_radius = neck_radius + cap_wall
main_cap = (
    cq.Workplane("XY")
    .workplane(offset=main_cap_bottom)
    .circle(main_cap_outer_radius)
    .extrude(main_cap_top - main_cap_bottom)
)
main_cap_cavity = (
    cq.Workplane("XY")
    .workplane(offset=main_cap_bottom)
    .circle(neck_radius + thread_clearance)
    .extrude(case_length + 0.2 - main_cap_bottom)
)
female_thread = helical_thread(
    neck_radius + thread_clearance,
    main_thread_start,
    main_thread_pitch,
    main_thread_turns,
    [(-0.2, -1.3), (1.55, -0.8), (1.55, 0.8), (-0.2, 1.3)],
)
main_cap = main_cap.cut(main_cap_cavity).cut(female_thread)
main_cap = add_grip_ribs(
    main_cap,
    main_cap_outer_radius,
    main_cap_bottom,
    main_cap_top - main_cap_bottom,
    24,
    0.45,
)

pod_bottom = main_cap_top
pod_top = pod_bottom + lead_pod_height
lead_pod = (
    cq.Workplane("XY")
    .workplane(offset=pod_bottom)
    .circle(lead_pod_diameter / 2)
    .extrude(lead_pod_height)
)
lead_pocket = (
    cq.Workplane("XY")
    .workplane(offset=pod_bottom + lead_pocket_floor)
    .circle(lead_pocket_diameter / 2)
    .extrude(lead_pod_height - lead_pocket_floor + 0.2)
)
lead_pod_thread = helical_thread(
    lead_pod_diameter / 2,
    lead_thread_start,
    lead_thread_pitch,
    lead_thread_turns,
    [(-0.8, -0.8), (1.0, -0.4), (1.0, 0.4), (-0.8, 0.8)],
)
main_cap = main_cap.union(lead_pod).cut(lead_pocket).union(lead_pod_thread)

lead_cap_bottom = lead_thread_start
lead_cap_top = pod_top + lead_cap_roof
lead_cap_outer_radius = lead_pod_diameter / 2 + lead_cap_wall
lead_cap = (
    cq.Workplane("XY")
    .workplane(offset=lead_cap_bottom)
    .circle(lead_cap_outer_radius)
    .extrude(lead_cap_top - lead_cap_bottom)
)
lead_cap_cavity = (
    cq.Workplane("XY")
    .workplane(offset=lead_cap_bottom)
    .circle(lead_pod_diameter / 2 + thread_clearance)
    .extrude(pod_top + 0.1 - lead_cap_bottom)
)
lead_cap_thread = helical_thread(
    lead_pod_diameter / 2 + thread_clearance,
    lead_thread_start,
    lead_thread_pitch,
    lead_thread_turns,
    [(-0.2, -1.05), (1.45, -0.65), (1.45, 0.65), (-0.2, 1.05)],
)
lead_cap = lead_cap.cut(lead_cap_cavity).cut(lead_cap_thread)
lead_cap = add_grip_ribs(
    lead_cap,
    lead_cap_outer_radius,
    lead_cap_bottom,
    lead_cap_top - lead_cap_bottom,
    20,
    0.35,
)

assembly = cq.Compound.makeCompound([case_body.val(), main_cap.val(), lead_cap.val()])


def export_step_files(output_directory):
    """Export the assembly parts as STEP files to the specified output directory."""
    output_directory.mkdir(parents=True, exist_ok=True)
    parts = {
        "ZirkelBox_Korpus.step": case_body,
        "ZirkelBox_Hauptdeckel.step": main_cap,
        "ZirkelBox_Minenfachdeckel.step": lead_cap,
    }
    for filename, part in parts.items():
        cq.exporters.export(
            part,
            str(output_directory / filename),
            exportType="STEP",
        )


export_step_files(Path(__file__).resolve().parent)
show(assembly)
