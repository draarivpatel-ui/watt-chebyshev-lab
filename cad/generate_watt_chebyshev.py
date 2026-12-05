#!/usr/bin/env python3
"""Generate deterministic binary STL artifacts for WattChebyshevLab.

The generator uses only the Python standard library.  It produces flat print
plates for the interchangeable Watt / Chebyshev-lambda / Hoekens bench plus
three inspection-only z-tier assembly previews.  All dimensions are millimetres.
No network, external CAD kernel, or third-party Python package is required.
"""

import json
import math
import sys
from pathlib import Path

if __package__ in (None, ''):
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import mesh_core as mesh
    import linkage_math as kin
else:
    from . import mesh_core as mesh
    from . import linkage_math as kin

ROOT = Path(__file__).resolve().parent

# Base plate and clearance architecture.
BASE_WIDTH_MM = 150.0
BASE_HEIGHT_MM = 110.0
BASE_CORNER_RADIUS_MM = 7.0
BASE_THICKNESS_MM = kin.BASE_THICKNESS_MM
MINIMUM_REQUIRED_CLEARANCE_MM = kin.MINIMUM_REQUIRED_CLEARANCE_MM

# The plate is indexed by exact hole IDs rather than visual ink.  C/H/W are the
# fixed pivots for Chebyshev, Hoekens, and Watt.  D1-D4 are datum holes for
# squaring or pinning the plate to a fixture.  Fixed-pivot pins are separate
# top-inserted parts installed only for the active build, so unused pivot holes
# stay empty and cannot collide with the moving linkage.  Coordinates are mm.
PIVOT_HOLES = {
    'H1_input': (42.0, 47.0),
    'H2_output': (65.0, 47.0),
    'C1_input': (42.0, 60.0),
    'C2_output': (62.0, 60.0),
    'W1_input': (40.0, 70.0),
    'W2_output': (100.0, 90.0),
    'D1_datum': (12.0, 12.0),
    'D2_datum': (138.0, 12.0),
    'D3_datum': (12.0, 98.0),
    'D4_datum': (138.0, 98.0),
}

# Ruler grooves are shallow recessed index marks: twelve 10 mm x-ticks and
# eight 10 mm y-ticks.  They do not project above the top face, so they cannot
# interfere with the lowest moving tier.
INDEX_GROOVE_DEPTH_MM = 0.35
INDEX_GROOVE_WIDTH_MM = 0.8

# Link specifications.  hole_positions are measured from the first joint along
# the capsule centerline.  The extended couplers place the exact tracer point at
# their final hole centers.
LINK_SPECS = {
    'watt_outer_bar': {
        'total_length_mm': 30.0,
        'hole_positions_mm': (0.0, 30.0),
        'role': 'Watt outer rocker; print two copies',
    },
    'watt_coupler': {
        'total_length_mm': 20.0,
        'hole_positions_mm': (0.0, 10.0, 20.0),
        'role': 'Watt coupler with exact midpoint tracer bore',
    },
    'chebyshev_crank': {
        'total_length_mm': 10.0,
        'hole_positions_mm': (0.0, 10.0),
        'role': 'Chebyshev lambda 1a input crank',
    },
    'chebyshev_coupler': {
        'total_length_mm': 50.0,
        'hole_positions_mm': (0.0, 25.0, 50.0),
        'role': 'Chebyshev lambda 2.5a coupler plus 2.5a collinear tracer extension',
    },
    'chebyshev_rocker': {
        'total_length_mm': 25.0,
        'hole_positions_mm': (0.0, 25.0),
        'role': 'Chebyshev lambda 2.5a output rocker',
    },
    'hoekens_crank': {
        'total_length_mm': 11.0,
        'hole_positions_mm': (0.0, 11.0),
        'role': 'Hoekens velocity-variant input crank',
    },
    'hoekens_coupler': {
        'total_length_mm': 56.5,
        'hole_positions_mm': (0.0, 28.0, 56.5),
        'role': 'Hoekens coupler plus collinear tracer extension to rp=56.5 mm',
    },
    'hoekens_rocker': {
        'total_length_mm': 28.0,
        'hole_positions_mm': (0.0, 28.0),
        'role': 'Hoekens output rocker',
    },
}

# Flat print-plate placements.  Coordinates are the first hole center of each
# loose part; there is no sacrificial backing plate in the STL.
LINK_PLACEMENTS = (
    {'part': 'watt_outer_bar_copy_1', 'spec': 'watt_outer_bar', 'x': 12.0, 'y': 14.0, 'rotation_deg': 0.0},
    {'part': 'watt_outer_bar_copy_2', 'spec': 'watt_outer_bar', 'x': 84.0, 'y': 14.0, 'rotation_deg': 0.0},
    {'part': 'watt_coupler', 'spec': 'watt_coupler', 'x': 12.0, 'y': 32.0, 'rotation_deg': 0.0},
    {'part': 'chebyshev_crank', 'spec': 'chebyshev_crank', 'x': 84.0, 'y': 32.0, 'rotation_deg': 0.0},
    {'part': 'chebyshev_coupler', 'spec': 'chebyshev_coupler', 'x': 12.0, 'y': 50.0, 'rotation_deg': 0.0},
    {'part': 'chebyshev_rocker', 'spec': 'chebyshev_rocker', 'x': 84.0, 'y': 50.0, 'rotation_deg': 0.0},
    {'part': 'hoekens_crank', 'spec': 'hoekens_crank', 'x': 12.0, 'y': 68.0, 'rotation_deg': 0.0},
    {'part': 'hoekens_coupler', 'spec': 'hoekens_coupler', 'x': 84.0, 'y': 68.0, 'rotation_deg': 0.0},
    {'part': 'hoekens_rocker', 'spec': 'hoekens_rocker', 'x': 12.0, 'y': 86.0, 'rotation_deg': 0.0},
)

ASSEMBLY_LINK_PARTS = {
    'watt': {
        'input': 'watt_outer_bar',
        'coupler': 'watt_coupler',
        'output': 'watt_outer_bar',
    },
    'chebyshev_lambda': {
        'input': 'chebyshev_crank',
        'coupler': 'chebyshev_coupler',
        'output': 'chebyshev_rocker',
    },
    'hoekens': {
        'input': 'hoekens_crank',
        'coupler': 'hoekens_coupler',
        'output': 'hoekens_rocker',
    },
}

ASSEMBLY_POSES = {
    'watt': 18.0,
    'chebyshev_lambda': 140.0,
    'hoekens': 140.0,
}

WATT_PLATE_CENTER = (70.0, 80.0)

CANONICAL_FLOAT_DECIMAL_PLACES = 10
CANONICAL_FLOAT_ZERO_THRESHOLD = 1.0e-12


def canonical_float(value):
    if not math.isfinite(value):
        raise ValueError('non-finite float cannot be written to dimensions.json')
    if abs(value) < CANONICAL_FLOAT_ZERO_THRESHOLD:
        return 0.0
    rounded = round(value, CANONICAL_FLOAT_DECIMAL_PLACES)
    if rounded == 0.0:
        return 0.0
    return rounded


def json_ready(value):
    if isinstance(value, dict):
        return {str(key): json_ready(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_ready(item) for item in value]
    if isinstance(value, float):
        return canonical_float(value)
    return value


def rectangle_groove(x0, y0, x1, y1):
    """Return clockwise and counter-clockwise loops for one shallow tick pocket.

    A 13 micron skew on one vertical edge avoids the degenerate horizontal-ray
    case that otherwise occurs when many identical axis-aligned rectangles are
    bridged during embedded ear triangulation.  The skew is dimensionally
    insignificant and is disclosed in metadata.
    """
    skew = 0.013
    ccw = [(x0, y0 + skew), (x1, y0), (x1, y1), (x0, y1 + skew)]
    if mesh.signed_area(ccw) <= 0.0:
        raise AssertionError('groove loop orientation is invalid')
    return list(reversed(ccw)), ccw, skew


def index_grooves():
    grooves = []
    for index in range(12):
        x = 20.0 + 10.0 * index
        half = INDEX_GROOVE_WIDTH_MM / 2.0
        cw, ccw, skew = rectangle_groove(x - half, 8.0, x + half, 14.0)
        grooves.append({
            'id': 'x_tick_%02d' % index,
            'center_mm': (x, 11.0),
            'loop_cw': cw,
            'loop_ccw': ccw,
            'skew_mm': skew,
            'width_mm': INDEX_GROOVE_WIDTH_MM,
            'depth_mm': INDEX_GROOVE_DEPTH_MM,
        })
    for index in range(8):
        y = 20.0 + 10.0 * index
        half = INDEX_GROOVE_WIDTH_MM / 2.0
        cw, ccw, skew = rectangle_groove(8.0, y - half, 14.0, y + half)
        grooves.append({
            'id': 'y_tick_%02d' % index,
            'center_mm': (11.0, y),
            'loop_cw': cw,
            'loop_ccw': ccw,
            'skew_mm': skew,
            'width_mm': INDEX_GROOVE_WIDTH_MM,
            'depth_mm': INDEX_GROOVE_DEPTH_MM,
        })
    return grooves


def validate_hole_index():
    centers = list(PIVOT_HOLES.items())
    minimum_edge_gap = float('inf')
    closest_pair = None
    for first_index in range(len(centers)):
        first_name, first_center = centers[first_index]
        if not (8.0 <= first_center[0] <= BASE_WIDTH_MM - 8.0 and 8.0 <= first_center[1] <= BASE_HEIGHT_MM - 8.0):
            raise AssertionError(first_name + ' lacks sufficient plate edge margin')
        for second_index in range(first_index + 1, len(centers)):
            second_name, second_center = centers[second_index]
            center_distance = mesh.distance_2d(first_center, second_center)
            edge_gap = center_distance - 2.0 * mesh.IDEAL_BORE_RADIUS_MM
            if edge_gap < minimum_edge_gap:
                minimum_edge_gap = edge_gap
                closest_pair = (first_name, second_name)
            if center_distance < 2.0 * mesh.IDEAL_BORE_RADIUS_MM + 1.0:
                raise AssertionError('pivot bores are too close: ' + first_name + ' / ' + second_name)
    return {
        'minimum_bore_edge_gap_mm': minimum_edge_gap,
        'closest_pair': closest_pair,
    }


def build_baseplate():
    """Build the flat indexed base plate as one manifold shell.

    All pivot and datum holes pass completely through the plate.  The active
    fixed-pivot pins are separate top-inserted parts; the plate itself has no
    upward posts and no downward protrusions.
    """
    outer = mesh.rounded_rectangle(BASE_WIDTH_MM, BASE_HEIGHT_MM, BASE_CORNER_RADIUS_MM, corner_segments=10)
    holes = [mesh.compensated_hole(center) for center in PIVOT_HOLES.values()]
    grooves = index_grooves()

    bottom_points, bottom_surface, bottom_area = mesh.triangulate_face_with_holes(outer, holes)
    top_hole_entries = holes + [{'points': groove['loop_cw']} for groove in grooves]
    top_points, top_surface, top_area = mesh.triangulate_face_with_holes(outer, top_hole_entries)

    triangles = []
    mesh.add_planar_face(triangles, bottom_points, bottom_surface, 0.0, upward=False)
    mesh.add_planar_face(triangles, top_points, top_surface, BASE_THICKNESS_MM, upward=True)
    mesh.add_side_wall_range(triangles, outer, 0.0, BASE_THICKNESS_MM)
    for hole in holes:
        mesh.add_side_wall_range(triangles, hole['points'], 0.0, BASE_THICKNESS_MM)

    groove_floor_z = BASE_THICKNESS_MM - INDEX_GROOVE_DEPTH_MM
    for groove in grooves:
        mesh.add_side_wall_range(triangles, groove['loop_cw'], groove_floor_z, BASE_THICKNESS_MM)
        floor = [(x, y, groove_floor_z) for x, y in groove['loop_ccw']]
        mesh.add_triangle(triangles, floor[0], floor[1], floor[2])
        mesh.add_triangle(triangles, floor[0], floor[2], floor[3])

    metadata = {
        'width_mm': BASE_WIDTH_MM,
        'height_mm': BASE_HEIGHT_MM,
        'thickness_mm': BASE_THICKNESS_MM,
        'pivot_holes_mm': {key: list(value) for key, value in PIVOT_HOLES.items()},
        'hole_ids': sorted(PIVOT_HOLES),
        'pivot_hole_count': len(holes),
        'ideal_bore_diameter_mm': mesh.IDEAL_BORE_DIAMETER_MM,
        'bore_polygon_effective_diameter_note': '64-sided bore circumradius compensated so flats are tangent to the ideal bore circle',
        'flat_bottom_note': 'the bottom face is planar at z=0; fixed pins are installed from the top and are nominally flush, never protruding below it',
        'index_grooves': [
            {
                'id': groove['id'],
                'center_mm': list(groove['center_mm']),
                'width_mm': groove['width_mm'],
                'depth_mm': groove['depth_mm'],
                'anti_degeneracy_skew_mm': groove['skew_mm'],
            }
            for groove in grooves
        ],
        'index_hole_validation': validate_hole_index(),
        'planar_material_area_mm2': bottom_area,
        'top_material_area_outside_grooves_mm2': top_area,
        'surface_triangles': len(bottom_surface) + len(top_surface),
    }
    return triangles, metadata

def build_link_mesh(spec_id):
    spec = LINK_SPECS[spec_id]
    total = spec['total_length_mm']
    outer = mesh.capsule_outline(total, mesh.LINK_BOSS_RADIUS_MM)
    holes = [mesh.compensated_hole((position, 0.0)) for position in spec['hole_positions_mm']]
    triangles, planar_area, surface_count, planar_count = mesh.extrude_face_at_zero(
        outer, holes, mesh.LINK_THICKNESS_MM)
    metadata = {
        'spec': spec_id,
        'role': spec['role'],
        'center_distance_total_mm': total,
        'hole_positions_mm': list(spec['hole_positions_mm']),
        'hole_count': len(holes),
        'thickness_mm': mesh.LINK_THICKNESS_MM,
        'boss_radius_mm': mesh.LINK_BOSS_RADIUS_MM,
        'planar_material_area_mm2': planar_area,
        'surface_triangles': surface_count,
        'planar_points': planar_count,
    }
    return triangles, metadata


def build_links_print_plate():
    meshes = {}
    geometry_metadata = {}
    for spec_id in sorted(LINK_SPECS):
        triangles, metadata = build_link_mesh(spec_id)
        meshes[spec_id] = triangles
        geometry_metadata[spec_id] = metadata

    triangles = []
    layout = []
    for item in LINK_PLACEMENTS:
        spec = LINK_SPECS[item['spec']]
        offset = (item['x'], item['y'], 0.0)
        triangles.extend(mesh.rotate_translate_triangles(meshes[item['spec']], item['rotation_deg'], offset))
        transformed_holes = [
            mesh.transformed_point((position, 0.0), item['rotation_deg'], offset)
            for position in spec['hole_positions_mm']
        ]
        layout.append({
            'part': item['part'],
            'spec': item['spec'],
            'role': spec['role'],
            'hole_centers_mm': [list(point) for point in transformed_holes],
            'nominal_hole_positions_mm': list(spec['hole_positions_mm']),
            'total_length_mm': spec['total_length_mm'],
            'rotation_deg': item['rotation_deg'],
            'thickness_mm': mesh.LINK_THICKNESS_MM,
        })
    return triangles, {'layout': layout, 'link_geometry': geometry_metadata, 'loose_part_count': len(layout)}


def fixed_input_pin_profile():
    return [
        (0.0, kin.PIN_SHAFT_RADIUS_MM),
        (kin.FIXED_INPUT_SEAT_CONE_START_Z_MM, kin.PIN_SHAFT_RADIUS_MM),
        (kin.FIXED_INPUT_SEAT_CONE_END_Z_MM, kin.FIXED_PIN_SEAT_RADIUS_MM),
        (kin.FIXED_INPUT_SEAT_CONE_END_Z_MM, kin.PIN_SHAFT_RADIUS_MM),
        (kin.FIXED_INPUT_POST_TIP_Z_MM, kin.PIN_SHAFT_RADIUS_MM),
    ]


def fixed_output_pin_profile():
    tier2_bottom = kin.tier_bottom_z(2)
    return [
        (0.0, kin.PIN_SHAFT_RADIUS_MM),
        (kin.FIXED_OUTPUT_SEAT_CONE_START_Z_MM, kin.PIN_SHAFT_RADIUS_MM),
        (kin.FIXED_OUTPUT_SEAT_CONE_END_Z_MM, kin.FIXED_PIN_SEAT_RADIUS_MM),
        (kin.FIXED_OUTPUT_SEAT_CONE_END_Z_MM, kin.PIN_SHAFT_RADIUS_MM),
        (kin.FIXED_OUTPUT_CONE_START_Z_MM, kin.PIN_SHAFT_RADIUS_MM),
        (kin.FIXED_OUTPUT_CONE_END_Z_MM, kin.FIXED_OUTPUT_SHOULDER_RADIUS_MM),
        (tier2_bottom, kin.FIXED_OUTPUT_SHOULDER_RADIUS_MM),
        (tier2_bottom, kin.PIN_SHAFT_RADIUS_MM),
        (kin.FIXED_OUTPUT_POST_TIP_Z_MM, kin.PIN_SHAFT_RADIUS_MM),
    ]


def build_fixed_pin(kind):
    if kind == 'fixed_input':
        profile = fixed_input_pin_profile()
    elif kind == 'fixed_output':
        profile = fixed_output_pin_profile()
    else:
        raise ValueError('unknown fixed pin kind ' + kind)
    return mesh.solid_revolution_mesh(profile), {
        'profile_z_radius_mm': [list(item) for item in profile],
        'overall_height_mm': profile[-1][0],
        'seat_radius_mm': kin.FIXED_PIN_SEAT_RADIUS_MM,
        'seat_contact_radius_mm': kin.BORE_INRADIUS_MM,
        'seat_contact_z_mm': kin.BASE_THICKNESS_MM,
        'bottom_z_mm': 0.0,
    }


def build_pins_print_plate():
    """Build fixed-pivot pins, moving-joint snap pins, and inter-tier spacers."""
    pin_plans = [
        {'part': 'fixed_input_pin', 'kind': 'fixed_input', 'x': 10.0, 'y': 10.0, 'use': 'top-inserted fixed input pivot for the active build'},
        {'part': 'fixed_input_pin_spare', 'kind': 'fixed_input', 'x': 22.0, 'y': 10.0, 'use': 'spare fixed-input pivot pin'},
        {'part': 'fixed_output_pin', 'kind': 'fixed_output', 'x': 34.0, 'y': 10.0, 'use': 'top-inserted fixed output pivot with high support shoulder'},
        {'part': 'fixed_output_pin_spare', 'kind': 'fixed_output', 'x': 46.0, 'y': 10.0, 'use': 'spare fixed-output pivot pin'},
        {'part': 'moving_joint_pin_1', 'kind': 'moving_joint', 'x': 58.0, 'y': 10.0, 'use': 'moving joint A or B; one required at each joint'},
        {'part': 'moving_joint_pin_2', 'kind': 'moving_joint', 'x': 70.0, 'y': 10.0, 'use': 'moving joint A or B; one required at each joint'},
        {'part': 'moving_joint_pin_spare_1', 'kind': 'moving_joint', 'x': 82.0, 'y': 10.0, 'use': 'spare moving-joint pin'},
        {'part': 'moving_joint_pin_spare_2', 'kind': 'moving_joint', 'x': 94.0, 'y': 10.0, 'use': 'spare moving-joint pin'},
    ]
    moving_pin_spec = mesh.slotted_pin_mesh(kin.MOVING_PIN_SHAFT_TOP_RELATIVE_Z_MM)

    triangles = []
    layout = []
    for item in pin_plans:
        if item['kind'] in ('fixed_input', 'fixed_output'):
            pin_triangles, fixed_metadata = build_fixed_pin(item['kind'])
            entry_metadata = fixed_metadata
            shank_diameter = mesh.PIN_NOMINAL_DIAMETER_MM
        else:
            pin_triangles = moving_pin_spec['triangles']
            entry_metadata = {
                'overall_height_mm': moving_pin_spec['overall_height_mm'],
                'central_relief_bore_diameter_mm': moving_pin_spec['central_relief_bore_diameter_mm'],
                'slot_count': moving_pin_spec['slot_count'],
                'slot_width_deg': moving_pin_spec['slot_width_deg'],
                'finger_width_deg': moving_pin_spec['finger_width_deg'],
                'slot_width_at_relief_bore_mm': moving_pin_spec['slot_width_at_relief_bore_mm'],
                'flexure_radial_wall_mm': moving_pin_spec['flexure_radial_wall_mm'],
            }
            shank_diameter = mesh.PIN_NOMINAL_DIAMETER_MM
        triangles.extend(mesh.translate_triangles(pin_triangles, (item['x'], item['y'], 0.0)))
        entry = {
            'part': item['part'],
            'kind': item['kind'],
            'use': item['use'],
            'center_xy_mm': [item['x'], item['y']],
            'shank_diameter_mm': shank_diameter,
        }
        entry.update(entry_metadata)
        if item['kind'] == 'moving_joint' or item['kind'] == 'spare_moving_joint':
            entry.update({
                'flange_diameter_mm': mesh.PIN_FLANGE_RADIUS_MM * 2.0,
                'shaft_top_z_mm': moving_pin_spec['shaft_top_z_mm'],
                'snap_ridge_max_diameter_mm': moving_pin_spec['snap_ridge_max_diameter_mm'],
                'snap_ridge_radial_interference_mm': moving_pin_spec['snap_ridge_radial_interference_mm'],
            })
        layout.append(entry)

    spacer_inner_radius = mesh.PIN_SHAFT_RADIUS_MM + 0.35
    spacer_outer_radius = kin.FIXED_OUTPUT_SHOULDER_RADIUS_MM
    gap01 = kin.vertical_gap_between_tiers(0, 1)
    gap12 = kin.vertical_gap_between_tiers(1, 2)
    spacer_plans = []
    for index in range(3):
        spacer_plans.append({
            'part': 'input_coupler_gap_spacer_%d' % (index + 1),
            'kind': 'input_coupler_gap_spacer',
            'height_mm': gap01,
            'x': 10.0 + 10.0 * index,
            'y': 28.0,
            'use': '2.60 mm spacer in the moving joint A stack; one required plus spares',
        })
    for index in range(3):
        spacer_plans.append({
            'part': 'coupler_output_gap_spacer_%d' % (index + 1),
            'kind': 'coupler_output_gap_spacer',
            'height_mm': gap12,
            'x': 50.0 + 10.0 * index,
            'y': 28.0,
            'use': '2.80 mm spacer in the moving joint B stack; one required plus spares',
        })

    spacer_layout = []
    for item in spacer_plans:
        spacer_mesh = mesh.annular_spacer_mesh(spacer_outer_radius, spacer_inner_radius, item['height_mm'], segments=64)
        triangles.extend(mesh.translate_triangles(spacer_mesh, (item['x'], item['y'], 0.0)))
        spacer_layout.append({
            'part': item['part'],
            'kind': item['kind'],
            'center_xy_mm': [item['x'], item['y']],
            'outer_diameter_mm': spacer_outer_radius * 2.0,
            'inner_diameter_mm': spacer_inner_radius * 2.0,
            'height_mm': item['height_mm'],
            'pin_radial_clearance_mm': spacer_inner_radius - mesh.PIN_SHAFT_RADIUS_MM,
            'use': item['use'],
        })
    return triangles, {
        'layout': layout,
        'pin_count': len(layout),
        'spacer_layout': spacer_layout,
        'spacer_count': len(spacer_layout),
        'pin_bore_ideal_diameter_mm': mesh.IDEAL_BORE_DIAMETER_MM,
        'pin_radial_clearance_mm': mesh.PIN_RADIAL_CLEARANCE_MM,
        'snap_ridge_radial_interference_mm': mesh.SNAP_RIDGE_RADIAL_INTERFERENCE_MM,
        'fixed_pivot_policy': 'fixed input and output pins are separate top-inserted parts used only at the two active pivot holes; their narrow bottom ends are nominally flush with z=0 and never project below the base',
        'per_joint_bill_of_materials': [
            {
                'joint': 'fixed input',
                'hardware': 'one fixed_input pin inserted from the top; conical seat stops at the base-top bore rim and the shaft tip ends at z=10.80 mm',
                'spacers': [],
            },
            {
                'joint': 'moving joint A (input to coupler)',
                'hardware': 'one moving_joint pin inserted upward with flange bottom at z=4.40 mm',
                'spacers': ['one 2.60 mm input_coupler_gap_spacer between tier-0 top and tier-1 bottom'],
            },
            {
                'joint': 'moving joint B (coupler to output)',
                'hardware': 'one moving_joint pin inserted upward with flange bottom at z=10.00 mm',
                'spacers': ['one 2.80 mm coupler_output_gap_spacer between tier-1 top and tier-2 bottom'],
            },
            {
                'joint': 'fixed output',
                'hardware': 'one fixed_output pin inserted from the top; slender shaft clears lower tiers and the printable conical shoulder supports tier 2 at z=17.00 mm',
                'spacers': [],
            },
        ],
        'tracer_policy': 'exact tracer points are the coupler bore centers; no protruding tracer pin is part of the swept collision model',
    }

def plate_point_for_mechanism(mechanism_id, point):
    if mechanism_id == 'watt':
        return (WATT_PLATE_CENTER[0] + point[0], WATT_PLATE_CENTER[1] + point[1])
    if mechanism_id == 'chebyshev_lambda':
        origin = PIVOT_HOLES['C1_input']
    elif mechanism_id == 'hoekens':
        origin = PIVOT_HOLES['H1_input']
    else:
        raise ValueError('unknown mechanism ' + mechanism_id)
    return (origin[0] + point[0], origin[1] + point[1])


def place_link_between(link_triangles, start, end, z_bottom):
    dx = end[0] - start[0]
    dy = end[1] - start[1]
    angle_deg = math.degrees(math.atan2(dy, dx))
    return mesh.rotate_translate_triangles(link_triangles, angle_deg, (start[0], start[1], z_bottom))


def build_assembly_preview(mechanism_id):
    """Build one inspection-only z-tier assembly preview for a mechanism."""
    pose = kin.pose_for(mechanism_id, ASSEMBLY_POSES[mechanism_id])
    base_triangles, base_metadata = build_baseplate()
    needed = ASSEMBLY_LINK_PARTS[mechanism_id]
    meshes = {}
    mesh_metadata = {}
    for spec_id in sorted(set(needed.values())):
        meshes[spec_id], mesh_metadata[spec_id] = build_link_mesh(spec_id)

    triangles = list(base_triangles)
    layout = []
    for link_name in sorted(pose['links'], key=lambda item: pose['links'][item]['tier']):
        link = pose['links'][link_name]
        spec_id = needed[link_name]
        start = plate_point_for_mechanism(mechanism_id, link['start'])
        end = plate_point_for_mechanism(mechanism_id, link['physical_end'])
        tier = link['tier']
        z_bottom = kin.tier_bottom_z(tier)
        triangles.extend(place_link_between(meshes[spec_id], start, end, z_bottom))
        layout.append({
            'part': link_name,
            'mesh_spec': spec_id,
            'tier': tier,
            'z_bottom_mm': z_bottom,
            'z_top_mm': z_bottom + kin.LINK_THICKNESS_MM,
            'start_joint_mm': list(start),
            'physical_end_mm': list(end),
            'kinematic_end_joint_mm': list(plate_point_for_mechanism(mechanism_id, link['end'])),
            'physical_centerline_length_mm': mesh.distance_2d(start, end),
        })
    tracer = plate_point_for_mechanism(mechanism_id, pose['tracer'])
    return triangles, {
        'mechanism': mechanism_id,
        'preview_theta_deg': ASSEMBLY_POSES[mechanism_id],
        'printability_note': 'inspection-only suspended z-tier assembly preview; do not print as one piece',
        'baseplate': base_metadata,
        'link_layout': layout,
        'tracer_point_mm': list(tracer),
        'mesh_geometry': mesh_metadata,
    }


def bounds_of(triangles):
    xs = []
    ys = []
    zs = []
    for triangle in triangles:
        for vertex in triangle:
            xs.append(vertex[0])
            ys.append(vertex[1])
            zs.append(vertex[2])
    return {
        'x_mm': [min(xs), max(xs)],
        'y_mm': [min(ys), max(ys)],
        'z_mm': [min(zs), max(zs)],
    }


def assert_manifold(triangles, label):
    undirected = {}
    directed = {}
    for triangle in triangles:
        for index in range(3):
            a = triangle[index]
            b = triangle[(index + 1) % 3]
            key = (a, b) if a <= b else (b, a)
            undirected[key] = undirected.get(key, 0) + 1
            directed[(a, b)] = directed.get((a, b), 0) + 1
    bad = [edge for edge, count in undirected.items() if count != 2]
    if bad:
        raise AssertionError(label + ' has %d non-manifold undirected edges' % len(bad))
    for edge in directed:
        if directed.get((edge[1], edge[0]), 0) != 1:
            raise AssertionError(label + ' has an oriented boundary edge')


def validate_bed_fit(bounds, label):
    x_width = bounds['x_mm'][1] - bounds['x_mm'][0]
    y_width = bounds['y_mm'][1] - bounds['y_mm'][0]
    if x_width > 180.0 + 1.0e-9 or y_width > 180.0 + 1.0e-9:
        raise AssertionError(label + ' exceeds the 180 x 180 mm print-bed envelope')
    if bounds['z_mm'][0] < -1.0e-9:
        raise AssertionError(label + ' extends below z=0')


def artifact_metrics(triangles, count, filename, role):
    volume = mesh.mesh_volume(triangles)
    if volume <= 0.0:
        raise AssertionError(filename + ' has non-positive signed volume')
    bounds = bounds_of(triangles)
    validate_bed_fit(bounds, filename)
    return {
        'triangles': count,
        'bytes': 84 + count * 50,
        'signed_volume_mm3': volume,
        'bounds_mm': bounds,
        'bed_footprint_mm': [bounds['x_mm'][1] - bounds['x_mm'][0], bounds['y_mm'][1] - bounds['y_mm'][0]],
        'role': role,
    }


def generate():
    analyses = {mechanism_id: kin.analyze_mechanism(mechanism_id, 1441) for mechanism_id in kin.MECHANISM_ORDER}
    audits = kin.all_collision_audits(samples_continuous=1441, samples_watt=991)
    for mechanism_id, audit in audits.items():
        if audit['collision_violations'] != 0:
            raise AssertionError(mechanism_id + ' collision audit found violations')
        if audit['minimum_clearance_lower_bound_mm'] < MINIMUM_REQUIRED_CLEARANCE_MM:
            raise AssertionError(mechanism_id + ' FDM clearance lower bound is below 0.30 mm')
        if audit['max_closure_error_mm'] > 1.0e-9:
            raise AssertionError(mechanism_id + ' closure error exceeds 1e-9 mm')

    base_triangles, base_metadata = build_baseplate()
    link_triangles, link_metadata = build_links_print_plate()
    pin_triangles, pin_metadata = build_pins_print_plate()
    preview_data = {}
    preview_triangles = {}
    for mechanism_id in kin.MECHANISM_ORDER:
        preview_triangles[mechanism_id], preview_data[mechanism_id] = build_assembly_preview(mechanism_id)

    outputs = [
        ('wattchebyshev_indexed_baseplate.stl', base_triangles, 'WattChebyshevLab indexed base plate', base_metadata, 'printable indexed base plate'),
        ('wattchebyshev_link_arm_print_plate.stl', link_triangles, 'WattChebyshevLab interchangeable link arm print plate', link_metadata, 'printable flat link-arm print plate'),
        ('wattchebyshev_snap_pin_print_plate.stl', pin_triangles, 'WattChebyshevLab slotted snap pins and tier spacers', pin_metadata, 'printable flat snap-pin and spacer print plate'),
    ]
    preview_filenames = {
        'watt': 'wattchebyshev_watt_z_tier_assembly_preview.stl',
        'chebyshev_lambda': 'wattchebyshev_chebyshev_lambda_z_tier_assembly_preview.stl',
        'hoekens': 'wattchebyshev_hoekens_z_tier_assembly_preview.stl',
    }
    for mechanism_id in kin.MECHANISM_ORDER:
        outputs.append((
            preview_filenames[mechanism_id],
            preview_triangles[mechanism_id],
            'WattChebyshevLab ' + mechanism_id + ' z-tier inspection preview; do not print as one piece',
            preview_data[mechanism_id],
            preview_data[mechanism_id]['printability_note'],
        ))

    stl_metadata = {}
    for filename, triangles, header, metadata, role in outputs:
        assert_manifold(triangles, filename)
        count = mesh.write_binary_stl(ROOT / filename, triangles, header)
        stl_metadata[filename] = artifact_metrics(triangles, count, filename, role)

    dimensions = {
        'schema': 'watt-chebyshev-lab.dimensions.v1',
        'units': 'mm unless otherwise noted',
        'design_intent': 'CAD-only parametric bench kit for comparing approximate straight-line linkages; no physical print result is claimed',
        'kinematic_models': {
            mechanism_id: {
                key: value for key, value in kin.MECHANISMS[mechanism_id].items()
            }
            for mechanism_id in kin.MECHANISM_ORDER
        },
        'kinematic_analyses': analyses,
        'collision_audits': audits,
        'float_canonicalization': {
            'decimal_places': CANONICAL_FLOAT_DECIMAL_PLACES,
            'zero_threshold': '1e-12',
            'policy': 'finite floats are rounded to ten decimal places; absolute values below 1e-12 are written as zero so metadata bytes do not depend on Python math-library last-bit noise',
        },
        'z_tier_architecture': {
            'base_thickness_mm': kin.BASE_THICKNESS_MM,
            'base_to_tier0_gap_mm': kin.BASE_TO_TIER0_GAP_MM,
            'link_thickness_mm': kin.LINK_THICKNESS_MM,
            'tier_bottom_z_mm': list(kin.TIER_BOTTOM_Z_MM),
            'tier_air_gaps_mm': [kin.vertical_gap_between_tiers(0, 1), kin.vertical_gap_between_tiers(1, 2)],
            'fixed_input_post_tip_z_mm': kin.FIXED_INPUT_POST_TIP_Z_MM,
            'joint_a_pin_tip_z_mm': kin.JOINT_A_PIN_TIP_Z_MM,
            'joint_b_pin_tip_z_mm': kin.JOINT_B_PIN_TIP_Z_MM,
            'fixed_output_cone_start_z_mm': kin.FIXED_OUTPUT_CONE_START_Z_MM,
            'fixed_output_cone_end_z_mm': kin.FIXED_OUTPUT_CONE_END_Z_MM,
            'tier_order': kin.TIER_ORDER,
            'minimum_required_clearance_mm': kin.MINIMUM_REQUIRED_CLEARANCE_MM,
        },
        'pivot_system': {
            'fixed_pivot_type': 'separate top-inserted fixed-pivot pins; no underside fixed-pivot pin flanges',
            'moving_pin_shaft_diameter_mm': mesh.PIN_NOMINAL_DIAMETER_MM,
            'moving_pin_shaft_radius_mm': mesh.PIN_SHAFT_RADIUS_MM,
            'ideal_bore_diameter_mm': mesh.IDEAL_BORE_DIAMETER_MM,
            'pin_bore_radial_clearance_mm': mesh.PIN_RADIAL_CLEARANCE_MM,
            'pin_bore_diametral_clearance_mm': mesh.PIN_DIAMETRAL_CLEARANCE_MM,
            'bore_polygon_segments': mesh.BORE_SEGMENTS,
            'snap_ridge_max_diameter_mm': mesh.SNAP_RIDGE_RADIUS_MM * 2.0,
            'snap_ridge_radial_interference_mm': mesh.SNAP_RIDGE_RADIAL_INTERFERENCE_MM,
            'fixed_input_post_collar_radius_mm': kin.FIXED_INPUT_POST_COLLAR_RADIUS_MM,
            'fixed_output_shoulder_radius_mm': kin.FIXED_OUTPUT_SHOULDER_RADIUS_MM,
        },
        'baseplate': base_metadata,
        'link_print_plate': link_metadata,
        'pin_print_plate': pin_metadata,
        'assembly_previews': preview_data,
        'stl_files': stl_metadata,
    }
    dimensions_path = ROOT / 'dimensions.json'
    dimensions_path.write_text(json.dumps(json_ready(dimensions), indent=2, sort_keys=True) + '\n', encoding='ascii')

    summary = {
        'status': 'ok',
        'stl_count': len(stl_metadata),
        'stl_files': {
            name: {
                'triangles': item['triangles'],
                'bytes': item['bytes'],
                'signed_volume_mm3': item['signed_volume_mm3'],
                'bed_footprint_mm': item['bed_footprint_mm'],
            }
            for name, item in stl_metadata.items()
        },
        'straight_line_metrics': {
            mechanism_id: {
                'max_abs_deviation_mm': analyses[mechanism_id]['max_abs_deviation_mm'],
                'stroke_projection_mm': analyses[mechanism_id]['stroke_projection_mm'],
                'velocity_variation_pct': analyses[mechanism_id]['velocity_variation_pct'],
            }
            for mechanism_id in kin.MECHANISM_ORDER
        },
        'collision_violations': {mechanism_id: audits[mechanism_id]['collision_violations'] for mechanism_id in audits},
        'minimum_clearance_lower_bound_mm': min(audit['minimum_clearance_lower_bound_mm'] for audit in audits.values()),
    }
    print(json.dumps(json_ready(summary), indent=2, sort_keys=True))
    return summary


def main():
    generate()
    return 0


if __name__ == '__main__':
    sys.exit(main())
