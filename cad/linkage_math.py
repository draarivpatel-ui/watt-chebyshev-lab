"""Exact planar kinematics and clearance audit for WattChebyshevLab.

The module is deliberately dependency-free.  Dimensions are millimetres and
angles are degrees at the public API boundary.  The four-bar solver uses direct
circle-circle intersection, not iterative numeric optimization.
"""

import itertools
import math

TAU = math.tau if hasattr(math, 'tau') else math.pi * 2.0

# Shared z-tier print architecture.  The levels are deliberately not a
# uniform pitch: their heights also leave room for the pin seats and support
# cones.  Input and coupler are separated by 2.60 mm; coupler and output by 2.80 mm.
# Both values far exceed the 0.30 mm clearance floor.
BASE_THICKNESS_MM = 4.0
BASE_TO_TIER0_GAP_MM = 1.60
LINK_THICKNESS_MM = 3.0
TIER0_BOTTOM_MM = BASE_THICKNESS_MM + BASE_TO_TIER0_GAP_MM
TIER_BOTTOM_Z_MM = (TIER0_BOTTOM_MM, 11.20, 17.00)
LINK_BOSS_RADIUS_MM = 6.5
MINIMUM_REQUIRED_CLEARANCE_MM = 0.30
PIN_SHAFT_RADIUS_MM = 2.5
PIN_RADIAL_CLEARANCE_MM = 0.32
BORE_INRADIUS_MM = PIN_SHAFT_RADIUS_MM + PIN_RADIAL_CLEARANCE_MM
SNAP_RIDGE_RADIAL_INTERFERENCE_MM = 0.20
SNAP_RIDGE_RADIUS_MM = BORE_INRADIUS_MM + SNAP_RIDGE_RADIAL_INTERFERENCE_MM
PIN_CLEARANCE_TIE_TOLERANCE_MM = 1.0e-12
CLEARANCE_TOLERANCE_MM = 1.0e-9

# Fixed pivots are separate top-inserted pins used only at the active holes.
# The input pin stops below the coupler tier.  The output pin stays slender
# through the lower tiers, then expands into a shallow printable cone and
# shoulder only in the air gap immediately below the output link.
FIXED_PIN_SEAT_RADIUS_MM = 3.7
FIXED_INPUT_SEAT_CONE_END_Z_MM = TIER_BOTTOM_Z_MM[0]
FIXED_OUTPUT_SEAT_CONE_END_Z_MM = 5.0
FIXED_INPUT_SEAT_CONE_START_Z_MM = BASE_THICKNESS_MM - (BORE_INRADIUS_MM - PIN_SHAFT_RADIUS_MM) / ((FIXED_PIN_SEAT_RADIUS_MM - BORE_INRADIUS_MM) / (FIXED_INPUT_SEAT_CONE_END_Z_MM - BASE_THICKNESS_MM))
FIXED_OUTPUT_SEAT_CONE_START_Z_MM = BASE_THICKNESS_MM - (BORE_INRADIUS_MM - PIN_SHAFT_RADIUS_MM) / ((FIXED_PIN_SEAT_RADIUS_MM - BORE_INRADIUS_MM) / (FIXED_OUTPUT_SEAT_CONE_END_Z_MM - BASE_THICKNESS_MM))
FIXED_INPUT_POST_COLLAR_RADIUS_MM = FIXED_PIN_SEAT_RADIUS_MM
FIXED_INPUT_POST_TIP_Z_MM = 10.80
FIXED_OUTPUT_SHOULDER_RADIUS_MM = 4.05
FIXED_OUTPUT_CONE_START_Z_MM = 14.60
FIXED_OUTPUT_CONE_END_Z_MM = 16.40
FIXED_OUTPUT_POST_TIP_Z_MM = 21.00

# One moving snap-pin geometry is used at both moving joints.  Its 1.20 mm
# flange ends exactly at the underside of the lower link in each joint stack;
# the 10 mm shaft then passes through the two links and their intervening
# spacer, while the flexible snap head stays clear of the next unconnected tier.
MOVING_PIN_FLANGE_RADIUS_MM = 3.8
MOVING_PIN_FLANGE_THICKNESS_MM = 1.20
MOVING_PIN_SHAFT_TOP_RELATIVE_Z_MM = 10.0
MOVING_PIN_TIP_RELATIVE_Z_MM = 12.0
JOINT_A_PIN_FLANGE_BOTTOM_Z_MM = BASE_THICKNESS_MM + 0.40
JOINT_A_PIN_TIP_Z_MM = JOINT_A_PIN_FLANGE_BOTTOM_Z_MM + MOVING_PIN_TIP_RELATIVE_Z_MM
JOINT_B_PIN_FLANGE_BOTTOM_Z_MM = TIER_BOTTOM_Z_MM[1] - MOVING_PIN_FLANGE_THICKNESS_MM
JOINT_B_PIN_TIP_Z_MM = JOINT_B_PIN_FLANGE_BOTTOM_Z_MM + MOVING_PIN_TIP_RELATIVE_Z_MM
INPUT_PIVOT_PIN_TIP_Z_MM = FIXED_INPUT_POST_TIP_Z_MM

TIER_ORDER = {
    'input': 0,
    'coupler': 1,
    'output': 2,
}

# Canonical Chebyshev lambda proportions, scaled with a = 10 mm:
# crank : ground : coupler : rocker = 1 : 2 : 2.5 : 2.5.
# The tracer is collinear with the coupler and is another 2.5a beyond the
# rocker joint, so A-to-P is 5a (50 mm) while A-to-B is 2.5a (25 mm).
CHEBYSHEV_LAMBDA = {
    'id': 'chebyshev_lambda',
    'display_name': "Chebyshev lambda linkage",
    'ground_mm': 20.0,
    'crank_mm': 10.0,
    'coupler_mm': 25.0,
    'rocker_mm': 25.0,
    'coupler_point_mm': 50.0,
    'coupler_beta_rad': 0.0,
    'branch': 1,
    'straight_start_deg': 90.0,
    'straight_end_deg': 270.0,
    'animation_start_deg': 0.0,
    'animation_end_deg': 360.0,
    'collision_start_deg': 0.0,
    'collision_end_deg': 360.0,
    'ratio_note': 'canonical 1:2:2.5:2.5 lambda proportions; tracer extension ratio AP/AB = 2',
}

# Hoekens variant published by UC Davis IEL as a velocity-oriented teaching
# example.  In the usual four-bar order the ratios are
# ground : crank : coupler : rocker = 2.3 : 1.1 : 2.8 : 2.8, with rp = 5.65
# units measured collinearly from the crank-end coupler joint.  Scale: 10 mm
# per ratio unit.
HOEKENS = {
    'id': 'hoekens',
    'display_name': "Hoekens velocity-oriented linkage",
    'ground_mm': 23.0,
    'crank_mm': 11.0,
    'coupler_mm': 28.0,
    'rocker_mm': 28.0,
    'coupler_point_mm': 56.5,
    'coupler_beta_rad': 0.0,
    'branch': 1,
    'straight_start_deg': 90.0,
    'straight_end_deg': 270.0,
    'animation_start_deg': 0.0,
    'animation_end_deg': 360.0,
    'collision_start_deg': 0.0,
    'collision_end_deg': 360.0,
    'ratio_note': 'UC Davis teaching ratios 2.3:1.1:2.8:2.8 with rp = 5.65; distinct velocity-oriented Hoekens variant',
}

# Symmetric Watt linkage.  At the centered pose the outer bars point inward
# horizontally, the coupler is vertical, and the midpoint traces the useful
# approximately straight segment.  a is half the coupler length and b is the
# outer-bar length.  Fixed pivots are (-b,-a) and (+b,+a), matching the classic
# Watt proportion diagram.
WATT = {
    'id': 'watt',
    'display_name': "Watt midpoint linkage",
    'coupler_half_mm': 10.0,
    'outer_bar_mm': 30.0,
    'coupler_mm': 20.0,
    'branch': 1,
    'straight_start_deg': -20.0,
    'straight_end_deg': 20.0,
    'animation_start_deg': -31.0,
    'animation_end_deg': 68.0,
    'collision_start_deg': -31.0,
    'collision_end_deg': 68.0,
    'ratio_note': 'classic symmetric Watt midpoint construction: coupler half-length a=10 mm, outer bars b=30 mm',
}

MECHANISMS = {
    'watt': WATT,
    'chebyshev_lambda': CHEBYSHEV_LAMBDA,
    'hoekens': HOEKENS,
}
MECHANISM_ORDER = ('watt', 'chebyshev_lambda', 'hoekens')


def distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def midpoint(a, b):
    return ((a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5)


def circle_intersection(c0, r0, c1, r1, branch):
    """Return the branch-selected intersection of two planar circles.

    branch=+1 chooses the point on one consistent side of the oriented line
    c0 -> c1; branch=-1 chooses its mirror.  A ValueError is raised when closure
    is geometrically impossible.
    """
    dx = c1[0] - c0[0]
    dy = c1[1] - c0[1]
    d = math.hypot(dx, dy)
    if d <= 1.0e-12:
        raise ValueError('concentric circle intersection is indeterminate')
    if d > r0 + r1 + 1.0e-10 or d < abs(r0 - r1) - 1.0e-10:
        raise ValueError('link closure impossible: circle separation %.12f outside [%0.12f, %.12f]' % (d, abs(r0 - r1), r0 + r1))
    along = (r0 * r0 - r1 * r1 + d * d) / (2.0 * d)
    height_sq = r0 * r0 - along * along
    if height_sq < -1.0e-9:
        raise ValueError('link closure impossible: negative intersection height %.12f' % height_sq)
    height = math.sqrt(max(0.0, height_sq))
    mx = c0[0] + along * dx / d
    my = c0[1] + along * dy / d
    sign = -1.0 if branch < 0 else 1.0
    return (
        mx - sign * dy / d * height,
        my + sign * dx / d * height,
    )


def fourbar_pose(spec, theta_deg):
    """Exact crank-rocker pose for the lambda and Hoekens embodiments."""
    theta = math.radians(theta_deg)
    ground = spec['ground_mm']
    fixed_input = (0.0, 0.0)
    fixed_output = (ground, 0.0)
    crank_end = (
        spec['crank_mm'] * math.cos(theta),
        spec['crank_mm'] * math.sin(theta),
    )
    rocker_end = circle_intersection(
        crank_end,
        spec['coupler_mm'],
        fixed_output,
        spec['rocker_mm'],
        spec['branch'],
    )

    # Coupler coordinate frame: x along A->B, beta measured from that axis.
    ax, ay = crank_end
    bx, by = rocker_end
    ux = (bx - ax) / spec['coupler_mm']
    uy = (by - ay) / spec['coupler_mm']
    beta = spec['coupler_beta_rad']
    cb = math.cos(beta)
    sb = math.sin(beta)
    rx = cb * ux - sb * uy
    ry = sb * ux + cb * uy
    tracer = (
        ax + spec['coupler_point_mm'] * rx,
        ay + spec['coupler_point_mm'] * ry,
    )

    closure_errors = (
        abs(distance(fixed_input, crank_end) - spec['crank_mm']),
        abs(distance(crank_end, rocker_end) - spec['coupler_mm']),
        abs(distance(fixed_output, rocker_end) - spec['rocker_mm']),
    )
    return {
        'id': spec['id'],
        'theta_deg': theta_deg,
        'fixed_input': fixed_input,
        'fixed_output': fixed_output,
        'input_joint': crank_end,
        'output_joint': rocker_end,
        'tracer': tracer,
        'closure_error_mm': max(closure_errors),
        'links': {
            'input': {
                'start': fixed_input,
                'end': crank_end,
                'joints': frozenset(('O2', 'A')),
                'physical_end': crank_end,
                'nominal_length_mm': spec['crank_mm'],
                'tier': TIER_ORDER['input'],
            },
            'coupler': {
                'start': crank_end,
                'end': rocker_end,
                'joints': frozenset(('A', 'B')),
                'physical_end': tracer,
                'nominal_length_mm': spec['coupler_point_mm'],
                'tier': TIER_ORDER['coupler'],
            },
            'output': {
                'start': fixed_output,
                'end': rocker_end,
                'joints': frozenset(('O4', 'B')),
                'physical_end': rocker_end,
                'nominal_length_mm': spec['rocker_mm'],
                'tier': TIER_ORDER['output'],
            },
        },
    }


def watt_pose(theta_deg):
    """Exact symmetric Watt linkage pose.

    theta_deg is the absolute angle of the left outer bar.  Zero degrees is the
    centered horizontal configuration.  The coupler midpoint is the tracer.
    """
    a = WATT['coupler_half_mm']
    b = WATT['outer_bar_mm']
    fixed_input = (-b, -a)
    fixed_output = (b, a)
    theta = math.radians(theta_deg)
    input_joint = (
        fixed_input[0] + b * math.cos(theta),
        fixed_input[1] + b * math.sin(theta),
    )
    output_joint = circle_intersection(
        input_joint,
        2.0 * a,
        fixed_output,
        b,
        WATT['branch'],
    )
    tracer = midpoint(input_joint, output_joint)
    closure_errors = (
        abs(distance(fixed_input, input_joint) - b),
        abs(distance(input_joint, output_joint) - 2.0 * a),
        abs(distance(fixed_output, output_joint) - b),
    )
    return {
        'id': 'watt',
        'theta_deg': theta_deg,
        'fixed_input': fixed_input,
        'fixed_output': fixed_output,
        'input_joint': input_joint,
        'output_joint': output_joint,
        'tracer': tracer,
        'closure_error_mm': max(closure_errors),
        'links': {
            'input': {
                'start': fixed_input,
                'end': input_joint,
                'joints': frozenset(('W1', 'A')),
                'physical_end': input_joint,
                'nominal_length_mm': b,
                'tier': TIER_ORDER['input'],
            },
            'coupler': {
                'start': input_joint,
                'end': output_joint,
                'joints': frozenset(('A', 'B')),
                'physical_end': output_joint,
                'nominal_length_mm': 2.0 * a,
                'tier': TIER_ORDER['coupler'],
            },
            'output': {
                'start': fixed_output,
                'end': output_joint,
                'joints': frozenset(('W2', 'B')),
                'physical_end': output_joint,
                'nominal_length_mm': b,
                'tier': TIER_ORDER['output'],
            },
        },
    }


def pose_for(mechanism_id, theta_deg):
    if mechanism_id == 'watt':
        return watt_pose(theta_deg)
    if mechanism_id in ('chebyshev_lambda', 'hoekens'):
        return fourbar_pose(MECHANISMS[mechanism_id], theta_deg)
    raise ValueError('unknown mechanism id ' + repr(mechanism_id))


def sample_range(start_deg, end_deg, count):
    if count < 2:
        raise ValueError('at least two samples are required')
    return [start_deg + (end_deg - start_deg) * index / (count - 1) for index in range(count)]


def tracer_positions(mechanism_id, start_deg, end_deg, count):
    return [pose_for(mechanism_id, theta).copy() for theta in sample_range(start_deg, end_deg, count)]


def analyze_positions(points, angles_deg):
    """Compute endpoint-line deviation and geometric velocity uniformity.

    The reference line is deliberately the line through the two endpoints of
    the disclosed audit window, not a hidden least-squares replacement.  The
    velocity figure is ds/dtheta in mm per radian of input angle; it is a
    kinematic velocity ratio independent of motor speed or hand speed.
    """
    if len(points) != len(angles_deg) or len(points) < 5:
        raise ValueError('positions and angles need matching lengths of at least five')
    p0 = points[0]
    p1 = points[-1]
    vx = p1[0] - p0[0]
    vy = p1[1] - p0[1]
    endpoint_distance = math.hypot(vx, vy)
    if endpoint_distance <= 1.0e-12:
        raise ValueError('straight-window endpoints coincide; cannot define reference line')
    ux = vx / endpoint_distance
    uy = vy / endpoint_distance
    nx = -uy
    ny = ux
    projections = []
    deviations = []
    for point in points:
        rx = point[0] - p0[0]
        ry = point[1] - p0[1]
        projections.append(rx * ux + ry * uy)
        deviations.append(rx * nx + ry * ny)

    velocities = []
    for index in range(1, len(points) - 1):
        dt = math.radians(angles_deg[index + 1] - angles_deg[index - 1])
        velocities.append((projections[index + 1] - projections[index - 1]) / dt)
    mean_velocity = sum(velocities) / len(velocities)
    if abs(mean_velocity) <= 1.0e-12:
        raise ValueError('mean geometric velocity is zero')
    variation = (max(velocities) - min(velocities)) / abs(mean_velocity) * 100.0
    return {
        'sample_count': len(points),
        'max_abs_deviation_mm': max(abs(value) for value in deviations),
        'min_signed_deviation_mm': min(deviations),
        'max_signed_deviation_mm': max(deviations),
        'rms_deviation_mm': math.sqrt(sum(value * value for value in deviations) / len(deviations)),
        'stroke_projection_mm': max(projections) - min(projections),
        'endpoint_distance_mm': endpoint_distance,
        'line_angle_deg': math.degrees(math.atan2(uy, ux)),
        'velocity_min_mm_per_rad': min(velocities),
        'velocity_max_mm_per_rad': max(velocities),
        'velocity_mean_mm_per_rad': mean_velocity,
        'velocity_variation_pct': variation,
        'projection_monotonic': all(projections[index + 1] >= projections[index] - 1.0e-10 for index in range(len(projections) - 1)),
        'endpoint_start_mm': p0,
        'endpoint_end_mm': p1,
        'unit_axis_mm': (ux, uy),
        'unit_normal_mm': (nx, ny),
    }


def analyze_mechanism(mechanism_id, sample_count=1441):
    spec = MECHANISMS[mechanism_id]
    start = spec['straight_start_deg']
    end = spec['straight_end_deg']
    angles = sample_range(start, end, sample_count)
    poses = [pose_for(mechanism_id, theta) for theta in angles]
    points = [pose['tracer'] for pose in poses]
    result = analyze_positions(points, angles)
    result.update({
        'mechanism': mechanism_id,
        'input_start_deg': start,
        'input_end_deg': end,
        'max_closure_error_mm': max(pose['closure_error_mm'] for pose in poses),
        'ratio_note': spec['ratio_note'],
    })
    return result


def coupler_curve(mechanism_id, sample_count=721):
    spec = MECHANISMS[mechanism_id]
    angles = sample_range(spec['animation_start_deg'], spec['animation_end_deg'], sample_count)
    curve = []
    closure_errors = []
    for theta in angles:
        try:
            pose = pose_for(mechanism_id, theta)
        except ValueError:
            continue
        curve.append({'theta_deg': theta, 'point': pose['tracer'], 'pose': pose})
        closure_errors.append(pose['closure_error_mm'])
    return {
        'mechanism': mechanism_id,
        'start_deg': spec['animation_start_deg'],
        'end_deg': spec['animation_end_deg'],
        'requested_samples': sample_count,
        'valid_samples': len(curve),
        'points': curve,
        'max_closure_error_mm': max(closure_errors) if closure_errors else float('nan'),
    }


def tier_bottom_z(tier):
    return TIER_BOTTOM_Z_MM[tier]


def tier_top_z(tier):
    return tier_bottom_z(tier) + LINK_THICKNESS_MM


def vertical_gap_between_tiers(first_tier, second_tier):
    """Positive empty air gap between two non-intersecting link z intervals."""
    first = (tier_bottom_z(first_tier), tier_top_z(first_tier))
    second = (tier_bottom_z(second_tier), tier_top_z(second_tier))
    if first[0] > second[0]:
        first, second = second, first
    return second[0] - first[1]


def point_segment_distance_2d(point, start, end):
    vx = end[0] - start[0]
    vy = end[1] - start[1]
    wx = point[0] - start[0]
    wy = point[1] - start[1]
    denominator = vx * vx + vy * vy
    if denominator <= 0.0:
        return math.hypot(wx, wy)
    parameter = max(0.0, min(1.0, (wx * vx + wy * vy) / denominator))
    closest = (start[0] + parameter * vx, start[1] + parameter * vy)
    return distance(point, closest)


def orientation_2d(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def segments_properly_intersect_2d(a, b, c, d):
    ab_c = orientation_2d(a, b, c)
    ab_d = orientation_2d(a, b, d)
    cd_a = orientation_2d(c, d, a)
    cd_b = orientation_2d(c, d, b)
    return (ab_c * ab_d < 0.0) and (cd_a * cd_b < 0.0)


def segment_distance_2d(a, b, c, d):
    if segments_properly_intersect_2d(a, b, c, d):
        return 0.0
    return min(
        point_segment_distance_2d(a, c, d),
        point_segment_distance_2d(b, c, d),
        point_segment_distance_2d(c, a, b),
        point_segment_distance_2d(d, a, b),
    )


def vertical_interval_gap(first_bottom, first_top, second_bottom, second_top):
    if first_top < second_bottom:
        return second_bottom - first_top
    if second_top < first_bottom:
        return first_bottom - second_top
    return 0.0


def hardware_piece(name, z_bottom, z_top, radius, center):
    return {
        'name': name,
        'z_bottom': z_bottom,
        'z_top': z_top,
        'radius': radius,
        'center': center,
    }


def hardware_assemblies_for_pose(pose):
    tier0_bottom = tier_bottom_z(0)
    tier0_top = tier_top_z(0)
    tier1_bottom = tier_bottom_z(1)
    tier1_top = tier_top_z(1)
    tier2_bottom = tier_bottom_z(2)
    joint_a_shaft_top = JOINT_A_PIN_FLANGE_BOTTOM_Z_MM + MOVING_PIN_SHAFT_TOP_RELATIVE_Z_MM
    joint_b_shaft_top = JOINT_B_PIN_FLANGE_BOTTOM_Z_MM + MOVING_PIN_SHAFT_TOP_RELATIVE_Z_MM
    return {
        'fixed_input_post': [
            hardware_piece('input_pin_seat_cone', 0.0, FIXED_INPUT_SEAT_CONE_END_Z_MM, FIXED_PIN_SEAT_RADIUS_MM, pose['fixed_input']),
            hardware_piece('input_post_shaft', FIXED_INPUT_SEAT_CONE_END_Z_MM, FIXED_INPUT_POST_TIP_Z_MM, PIN_SHAFT_RADIUS_MM, pose['fixed_input']),
        ],
        'fixed_output_post': [
            hardware_piece('output_pin_seat_cone', 0.0, FIXED_OUTPUT_SEAT_CONE_END_Z_MM, FIXED_PIN_SEAT_RADIUS_MM, pose['fixed_output']),
            hardware_piece('output_post_slender_shaft', FIXED_OUTPUT_SEAT_CONE_END_Z_MM, FIXED_OUTPUT_CONE_START_Z_MM, PIN_SHAFT_RADIUS_MM, pose['fixed_output']),
            hardware_piece('output_support_cone_and_shoulder', FIXED_OUTPUT_CONE_START_Z_MM, tier2_bottom, FIXED_OUTPUT_SHOULDER_RADIUS_MM, pose['fixed_output']),
            hardware_piece('output_post_upper_shaft', tier2_bottom, FIXED_OUTPUT_POST_TIP_Z_MM, PIN_SHAFT_RADIUS_MM, pose['fixed_output']),
        ],
        'joint_a_pin_stack': [
            hardware_piece('joint_a_flange', JOINT_A_PIN_FLANGE_BOTTOM_Z_MM, tier0_bottom, MOVING_PIN_FLANGE_RADIUS_MM, pose['input_joint']),
            hardware_piece('joint_a_shaft', tier0_bottom, joint_a_shaft_top, PIN_SHAFT_RADIUS_MM, pose['input_joint']),
            hardware_piece('joint_a_spacer', tier0_top, tier1_bottom, FIXED_OUTPUT_SHOULDER_RADIUS_MM, pose['input_joint']),
            hardware_piece('joint_a_snap_head', joint_a_shaft_top, JOINT_A_PIN_TIP_Z_MM, SNAP_RIDGE_RADIUS_MM, pose['input_joint']),
        ],
        'joint_b_pin_stack': [
            hardware_piece('joint_b_flange', JOINT_B_PIN_FLANGE_BOTTOM_Z_MM, tier1_bottom, MOVING_PIN_FLANGE_RADIUS_MM, pose['output_joint']),
            hardware_piece('joint_b_shaft', tier1_bottom, joint_b_shaft_top, PIN_SHAFT_RADIUS_MM, pose['output_joint']),
            hardware_piece('joint_b_spacer', tier1_top, tier2_bottom, FIXED_OUTPUT_SHOULDER_RADIUS_MM, pose['output_joint']),
            hardware_piece('joint_b_snap_head', joint_b_shaft_top, JOINT_B_PIN_TIP_Z_MM, SNAP_RIDGE_RADIUS_MM, pose['output_joint']),
        ],
    }


HARDWARE_INTENTIONAL_LINKS = {
    'fixed_input_post': frozenset(('input',)),
    'fixed_output_post': frozenset(('output',)),
    'joint_a_pin_stack': frozenset(('input', 'coupler')),
    'joint_b_pin_stack': frozenset(('coupler', 'output')),
}


def clearance_lower_bound(horizontal_clearance, vertical_gap):
    return math.hypot(max(0.0, horizontal_clearance), vertical_gap)


def hardware_link_clearance(piece, link):
    vertical_gap = vertical_interval_gap(
        piece['z_bottom'], piece['z_top'], tier_bottom_z(link['tier']), tier_top_z(link['tier']))
    centerline_distance = point_segment_distance_2d(piece['center'], link['start'], link['physical_end'])
    horizontal_clearance = centerline_distance - (piece['radius'] + LINK_BOSS_RADIUS_MM)
    return horizontal_clearance, vertical_gap, clearance_lower_bound(horizontal_clearance, vertical_gap), centerline_distance


def hardware_pair_clearance(first, second):
    vertical_gap = vertical_interval_gap(first['z_bottom'], first['z_top'], second['z_bottom'], second['z_top'])
    center_distance = distance(first['center'], second['center'])
    horizontal_clearance = center_distance - (first['radius'] + second['radius'])
    return horizontal_clearance, vertical_gap, clearance_lower_bound(horizontal_clearance, vertical_gap), center_distance


def collision_audit(mechanism_id, sample_count):
    """Conservative hardware-level rigid-body clearance audit for one mechanism."""
    spec = MECHANISMS[mechanism_id]
    start = spec['collision_start_deg']
    end = spec['collision_end_deg']
    if len(set(TIER_ORDER.values())) != len(TIER_ORDER):
        raise AssertionError('z-tier assignments are not unique')
    tier_gaps = [vertical_gap_between_tiers(0, 1), vertical_gap_between_tiers(1, 2)]
    if min(tier_gaps) < MINIMUM_REQUIRED_CLEARANCE_MM:
        raise AssertionError('custom z-tier levels do not preserve the required FDM clearance')
    if FIXED_INPUT_POST_TIP_Z_MM + MINIMUM_REQUIRED_CLEARANCE_MM > tier_bottom_z(1):
        raise AssertionError('fixed-input post tip enters the coupler tier')
    if JOINT_A_PIN_TIP_Z_MM + MINIMUM_REQUIRED_CLEARANCE_MM > tier_bottom_z(2):
        raise AssertionError('joint-A pin tip enters the output tier')
    if FIXED_OUTPUT_CONE_START_Z_MM < tier_top_z(1) + MINIMUM_REQUIRED_CLEARANCE_MM:
        raise AssertionError('output support cone starts inside the coupler clearance zone')
    if JOINT_A_PIN_FLANGE_BOTTOM_Z_MM < BASE_THICKNESS_MM + MINIMUM_REQUIRED_CLEARANCE_MM:
        raise AssertionError('joint-A moving flange does not clear the base plate')

    pair_samples = 0
    hardware_pair_samples = 0
    connected_overlap_pair_samples = 0
    unconnected_overlap_pair_samples = 0
    violations = []
    minimum_vertical_gap = float('inf')
    minimum_horizontal_clearance = float('inf')
    minimum_clearance_lower_bound = float('inf')
    minimum_hardware_clearance_lower_bound = float('inf')
    maximum_horizontal_overlap = 0.0
    max_closure_error = 0.0
    fixed_output_pin_min_clearance = float('inf')
    fixed_output_pin_closest = None
    hardware_closest = None
    moving_part_base_minimum_gap = min(
        tier_bottom_z(0) - BASE_THICKNESS_MM,
        JOINT_A_PIN_FLANGE_BOTTOM_Z_MM - BASE_THICKNESS_MM,
    )

    for theta in sample_range(start, end, sample_count):
        pose = pose_for(mechanism_id, theta)
        max_closure_error = max(max_closure_error, pose['closure_error_mm'])
        links = pose['links']

        fixed_output = pose['fixed_output']
        for link_name in ('input', 'coupler'):
            link = links[link_name]
            shaft_distance = point_segment_distance_2d(
                fixed_output, link['start'], link['physical_end'])
            shaft_clearance = shaft_distance - (LINK_BOSS_RADIUS_MM + PIN_SHAFT_RADIUS_MM)
            clearance_is_better = shaft_clearance < fixed_output_pin_min_clearance - PIN_CLEARANCE_TIE_TOLERANCE_MM
            clearance_is_tied = abs(shaft_clearance - fixed_output_pin_min_clearance) <= PIN_CLEARANCE_TIE_TOLERANCE_MM
            if fixed_output_pin_closest is not None:
                candidate_key = (theta, link_name)
                current_key = (fixed_output_pin_closest['theta_deg'], fixed_output_pin_closest['link'])
                clearance_is_canonical_tie = clearance_is_tied and candidate_key < current_key
            else:
                clearance_is_canonical_tie = False
            if clearance_is_better or clearance_is_canonical_tie:
                fixed_output_pin_min_clearance = shaft_clearance
                fixed_output_pin_closest = {
                    'theta_deg': theta,
                    'link': link_name,
                    'centerline_distance_mm': shaft_distance,
                }
            if shaft_clearance < MINIMUM_REQUIRED_CLEARANCE_MM:
                violations.append({
                    'theta_deg': theta,
                    'first': 'fixed_output_post_slender_shaft',
                    'second': link_name,
                    'vertical_gap_mm': 0.0,
                    'horizontal_clearance_mm': shaft_clearance,
                    'kind': 'fixed_post_to_unconnected_link',
                })

        for first_name, second_name in itertools.combinations(sorted(links), 2):
            first = links[first_name]
            second = links[second_name]
            vertical_gap = vertical_gap_between_tiers(first['tier'], second['tier'])
            centerline_distance = segment_distance_2d(
                first['start'], first['physical_end'], second['start'], second['physical_end'])
            horizontal_clearance = centerline_distance - 2.0 * LINK_BOSS_RADIUS_MM
            lower_bound = clearance_lower_bound(horizontal_clearance, vertical_gap)
            pair_samples += 1
            minimum_vertical_gap = min(minimum_vertical_gap, vertical_gap)
            minimum_horizontal_clearance = min(minimum_horizontal_clearance, horizontal_clearance)
            minimum_clearance_lower_bound = min(minimum_clearance_lower_bound, lower_bound)
            if horizontal_clearance < 0.0:
                maximum_horizontal_overlap = max(maximum_horizontal_overlap, -horizontal_clearance)
                if first['joints'] & second['joints']:
                    connected_overlap_pair_samples += 1
                else:
                    unconnected_overlap_pair_samples += 1
            if (vertical_gap < MINIMUM_REQUIRED_CLEARANCE_MM
                    and horizontal_clearance < MINIMUM_REQUIRED_CLEARANCE_MM):
                violations.append({
                    'theta_deg': theta,
                    'first': first_name,
                    'second': second_name,
                    'vertical_gap_mm': vertical_gap,
                    'horizontal_clearance_mm': horizontal_clearance,
                    'kind': 'link_to_link',
                })

        assemblies = hardware_assemblies_for_pose(pose)
        hardware_items = []
        for assembly_name in sorted(assemblies):
            for piece in assemblies[assembly_name]:
                hardware_items.append((assembly_name, piece))

        for assembly_name, piece in hardware_items:
            intentional = HARDWARE_INTENTIONAL_LINKS[assembly_name]
            for link_name in sorted(links):
                if link_name in intentional:
                    continue
                horizontal, vertical, lower_bound, centerline_distance = hardware_link_clearance(piece, links[link_name])
                hardware_pair_samples += 1
                if lower_bound < minimum_hardware_clearance_lower_bound:
                    minimum_hardware_clearance_lower_bound = lower_bound
                    hardware_closest = {
                        'kind': 'hardware_to_link',
                        'assembly': assembly_name,
                        'piece': piece['name'],
                        'second': link_name,
                        'theta_deg': theta,
                        'horizontal_clearance_mm': horizontal,
                        'vertical_gap_mm': vertical,
                        'centerline_distance_mm': centerline_distance,
                        'clearance_lower_bound_mm': lower_bound,
                    }
                if vertical < MINIMUM_REQUIRED_CLEARANCE_MM and horizontal < MINIMUM_REQUIRED_CLEARANCE_MM:
                    violations.append({
                        'theta_deg': theta,
                        'first': assembly_name + ':' + piece['name'],
                        'second': link_name,
                        'vertical_gap_mm': vertical,
                        'horizontal_clearance_mm': horizontal,
                        'kind': 'hardware_to_link',
                    })

        for first_index in range(len(hardware_items)):
            first_assembly, first_piece = hardware_items[first_index]
            for second_index in range(first_index + 1, len(hardware_items)):
                second_assembly, second_piece = hardware_items[second_index]
                if first_assembly == second_assembly:
                    continue
                if first_assembly.startswith('fixed_') and second_assembly.startswith('fixed_'):
                    continue
                horizontal, vertical, lower_bound, center_distance_value = hardware_pair_clearance(first_piece, second_piece)
                hardware_pair_samples += 1
                if lower_bound < minimum_hardware_clearance_lower_bound:
                    minimum_hardware_clearance_lower_bound = lower_bound
                    hardware_closest = {
                        'kind': 'hardware_to_hardware',
                        'assembly': first_assembly,
                        'piece': first_piece['name'],
                        'second': second_assembly + ':' + second_piece['name'],
                        'theta_deg': theta,
                        'horizontal_clearance_mm': horizontal,
                        'vertical_gap_mm': vertical,
                        'centerline_distance_mm': center_distance_value,
                        'clearance_lower_bound_mm': lower_bound,
                    }
                if vertical < MINIMUM_REQUIRED_CLEARANCE_MM and horizontal < MINIMUM_REQUIRED_CLEARANCE_MM:
                    violations.append({
                        'theta_deg': theta,
                        'first': first_assembly + ':' + first_piece['name'],
                        'second': second_assembly + ':' + second_piece['name'],
                        'vertical_gap_mm': vertical,
                        'horizontal_clearance_mm': horizontal,
                        'kind': 'hardware_to_hardware',
                    })

    if moving_part_base_minimum_gap < MINIMUM_REQUIRED_CLEARANCE_MM:
        violations.append({
            'theta_deg': start,
            'first': 'base_plate_top',
            'second': 'moving_hardware_or_lowest_link',
            'vertical_gap_mm': moving_part_base_minimum_gap,
            'horizontal_clearance_mm': 0.0,
            'kind': 'base_plate_clearance',
        })

    return {
        'mechanism': mechanism_id,
        'sample_count': sample_count,
        'theta_min_deg': start,
        'theta_max_deg': end,
        'pair_sample_count': pair_samples,
        'hardware_pair_sample_count': hardware_pair_samples,
        'model': 'hardware-level conservative capsules and cylindrical pin/support segments; pivot bores treated as solid; intentional coaxial joints excluded',
        'tier_order': dict(TIER_ORDER),
        'link_thickness_mm': LINK_THICKNESS_MM,
        'tier_bottom_z_mm': list(TIER_BOTTOM_Z_MM),
        'tier_air_gaps_mm': tier_gaps,
        'tier0_bottom_z_mm': tier_bottom_z(0),
        'top_z_mm': max(tier_top_z(max(TIER_ORDER.values())), JOINT_B_PIN_TIP_Z_MM, FIXED_OUTPUT_POST_TIP_Z_MM),
        'base_to_lowest_link_air_gap_mm': BASE_TO_TIER0_GAP_MM,
        'moving_part_to_base_minimum_air_gap_mm': moving_part_base_minimum_gap,
        'minimum_required_clearance_mm': MINIMUM_REQUIRED_CLEARANCE_MM,
        'minimum_vertical_gap_mm': minimum_vertical_gap,
        'minimum_horizontal_clearance_mm': minimum_horizontal_clearance,
        'maximum_horizontal_overlap_mm': maximum_horizontal_overlap,
        'minimum_clearance_lower_bound_mm': minimum_clearance_lower_bound,
        'minimum_hardware_clearance_lower_bound_mm': minimum_hardware_clearance_lower_bound,
        'hardware_closest': hardware_closest,
        'connected_overlap_pair_samples': connected_overlap_pair_samples,
        'unconnected_overlap_pair_samples': unconnected_overlap_pair_samples,
        'collision_violations': len(violations),
        'collision_violation_examples': violations[:5],
        'max_closure_error_mm': max_closure_error,
        'pin_tip_model': {
            'fixed_input_post_tip_z_mm': FIXED_INPUT_POST_TIP_Z_MM,
            'joint_a_pin_tip_z_mm': JOINT_A_PIN_TIP_Z_MM,
            'joint_b_pin_tip_z_mm': JOINT_B_PIN_TIP_Z_MM,
            'fixed_input_post_tip_to_coupler_air_gap_mm': tier_bottom_z(1) - FIXED_INPUT_POST_TIP_Z_MM,
            'joint_a_tip_to_output_air_gap_mm': tier_bottom_z(2) - JOINT_A_PIN_TIP_Z_MM,
            'output_post_shaft_radius_mm': PIN_SHAFT_RADIUS_MM,
            'output_post_shaft_min_unconnected_clearance_mm': fixed_output_pin_min_clearance,
            'output_post_shaft_closest': fixed_output_pin_closest,
        },
        'output_support_model': {
            'type': 'separate top-inserted fixed-output pin with printable conical shoulder above the coupler tier',
            'cone_start_z_mm': FIXED_OUTPUT_CONE_START_Z_MM,
            'cone_end_z_mm': FIXED_OUTPUT_CONE_END_Z_MM,
            'shoulder_radius_mm': FIXED_OUTPUT_SHOULDER_RADIUS_MM,
            'supports_output_at_z_mm': tier_bottom_z(2),
            'coupler_to_support_minimum_vertical_gap_mm': FIXED_OUTPUT_CONE_START_Z_MM - tier_top_z(1),
        },
    }

def all_collision_audits(samples_continuous=1441, samples_watt=991):
    return {
        'watt': collision_audit('watt', samples_watt),
        'chebyshev_lambda': collision_audit('chebyshev_lambda', samples_continuous),
        'hoekens': collision_audit('hoekens', samples_continuous),
    }
