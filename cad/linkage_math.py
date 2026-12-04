"""Exact planar kinematics and clearance audit for WattChebyshevLab.

The module is deliberately dependency-free.  Dimensions are millimetres and
angles are degrees at the public API boundary.  The four-bar solver uses direct
circle-circle intersection, not iterative numeric optimization.
"""

import itertools
import math

TAU = math.tau if hasattr(math, 'tau') else math.pi * 2.0

# Shared z-tier print architecture.  The levels are deliberately not a
# uniform pitch: their heights also leave room for the minimum-length snap-pin
# flexure tips.  Input and coupler are separated by 2.60 mm; coupler and output
# by 2.80 mm.  Both values far exceed the 0.30 mm clearance floor.
BASE_THICKNESS_MM = 4.0
BASE_TO_TIER0_GAP_MM = 1.60
PIN_FLANGE_THICKNESS_MM = 1.20
LINK_THICKNESS_MM = 3.0
TIER0_BOTTOM_MM = BASE_THICKNESS_MM + 0.40 + PIN_FLANGE_THICKNESS_MM
TIER_BOTTOM_Z_MM = (TIER0_BOTTOM_MM, 11.20, 17.00)
LINK_BOSS_RADIUS_MM = 6.5
MINIMUM_REQUIRED_CLEARANCE_MM = 0.30
PIN_SHAFT_RADIUS_MM = 2.5
PIN_CLEARANCE_TIE_TOLERANCE_MM = 1.0e-12
FIXED_INPUT_SNAP_TIP_Z_MM = 10.80
MOVING_JOINT_SNAP_TIP_Z_MM = 16.40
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


def collision_audit(mechanism_id, sample_count):
    """Conservative rigid-body clearance audit for one mechanism.

    Each moving link is treated as a full capsule of radius LINK_BOSS_RADIUS_MM
    around its physical centerline, even though pivot bores remove material.
    For the extended lambda/Hoekens couplers the capsule extends all the way to
    the tracer end.  A reportable collision requires both horizontal clearance
    and vertical clearance below 0.30 mm.  Intentional coaxial pivot joints are
    still counted as horizontal overlaps for transparency, but the unique z
    tiers keep every independent rigid body separated by at least 2.60 mm.
    """
    spec = MECHANISMS[mechanism_id]
    start = spec['collision_start_deg']
    end = spec['collision_end_deg']
    if len(set(TIER_ORDER.values())) != len(TIER_ORDER):
        raise AssertionError('z-tier assignments are not unique')
    tier_gaps = [vertical_gap_between_tiers(0, 1), vertical_gap_between_tiers(1, 2)]
    if min(tier_gaps) < MINIMUM_REQUIRED_CLEARANCE_MM:
        raise AssertionError('custom z-tier levels do not preserve the required FDM clearance')
    if FIXED_INPUT_SNAP_TIP_Z_MM + MINIMUM_REQUIRED_CLEARANCE_MM > tier_bottom_z(1):
        raise AssertionError('fixed-input snap tip enters the coupler tier')
    if MOVING_JOINT_SNAP_TIP_Z_MM + MINIMUM_REQUIRED_CLEARANCE_MM > tier_bottom_z(2):
        raise AssertionError('moving-joint snap tip enters the output tier')

    pair_samples = 0
    connected_overlap_pair_samples = 0
    unconnected_overlap_pair_samples = 0
    violations = []
    minimum_vertical_gap = float('inf')
    minimum_horizontal_clearance = float('inf')
    minimum_clearance_lower_bound = float('inf')
    maximum_horizontal_overlap = 0.0
    max_closure_error = 0.0
    fixed_output_pin_min_clearance = float('inf')
    fixed_output_pin_closest = None

    for theta in sample_range(start, end, sample_count):
        pose = pose_for(mechanism_id, theta)
        max_closure_error = max(max_closure_error, pose['closure_error_mm'])
        links = pose['links']

        # The long fixed-output pivot is a slender 5 mm shaft where it passes
        # the input/coupler heights.  Its snap feature is above the output
        # link, so radius 2.5 mm is the correct conservative radius for these
        # unconnected swept bodies.  The output rocker itself is coaxial and
        # therefore intentional rather than a collision.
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
                    'first': 'fixed_output_pin_shaft',
                    'second': link_name,
                    'vertical_gap_mm': 0.0,
                    'horizontal_clearance_mm': shaft_clearance,
                })

        for first_name, second_name in itertools.combinations(sorted(links), 2):
            first = links[first_name]
            second = links[second_name]
            vertical_gap = vertical_gap_between_tiers(first['tier'], second['tier'])
            centerline_distance = segment_distance_2d(
                first['start'], first['physical_end'], second['start'], second['physical_end'])
            horizontal_clearance = centerline_distance - 2.0 * LINK_BOSS_RADIUS_MM
            if horizontal_clearance >= 0.0:
                clearance_lower_bound = math.hypot(horizontal_clearance, vertical_gap)
            else:
                clearance_lower_bound = vertical_gap
            pair_samples += 1
            minimum_vertical_gap = min(minimum_vertical_gap, vertical_gap)
            minimum_horizontal_clearance = min(minimum_horizontal_clearance, horizontal_clearance)
            minimum_clearance_lower_bound = min(minimum_clearance_lower_bound, clearance_lower_bound)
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
                })

    return {
        'mechanism': mechanism_id,
        'sample_count': sample_count,
        'theta_min_deg': start,
        'theta_max_deg': end,
        'pair_sample_count': pair_samples,
        'model': 'conservative capsules to physical tracer ends; pivot bores treated as solid',
        'tier_order': dict(TIER_ORDER),
        'link_thickness_mm': LINK_THICKNESS_MM,
        'tier_bottom_z_mm': list(TIER_BOTTOM_Z_MM),
        'tier_air_gaps_mm': tier_gaps,
        'tier0_bottom_z_mm': tier_bottom_z(0),
        'top_z_mm': tier_top_z(max(TIER_ORDER.values())),
        'base_to_lowest_link_air_gap_mm': BASE_TO_TIER0_GAP_MM,
        'minimum_required_clearance_mm': MINIMUM_REQUIRED_CLEARANCE_MM,
        'minimum_vertical_gap_mm': minimum_vertical_gap,
        'minimum_horizontal_clearance_mm': minimum_horizontal_clearance,
        'maximum_horizontal_overlap_mm': maximum_horizontal_overlap,
        'minimum_clearance_lower_bound_mm': minimum_clearance_lower_bound,
        'connected_overlap_pair_samples': connected_overlap_pair_samples,
        'unconnected_overlap_pair_samples': unconnected_overlap_pair_samples,
        'collision_violations': len(violations),
        'collision_violation_examples': violations[:5],
        'max_closure_error_mm': max_closure_error,
        'pin_stack_model': {
            'fixed_input_snap_tip_z_mm': FIXED_INPUT_SNAP_TIP_Z_MM,
            'moving_joint_snap_tip_z_mm': MOVING_JOINT_SNAP_TIP_Z_MM,
            'fixed_input_tip_to_coupler_air_gap_mm': tier_bottom_z(1) - FIXED_INPUT_SNAP_TIP_Z_MM,
            'moving_joint_tip_to_output_air_gap_mm': tier_bottom_z(2) - MOVING_JOINT_SNAP_TIP_Z_MM,
            'fixed_output_shaft_radius_mm': PIN_SHAFT_RADIUS_MM,
            'fixed_output_shaft_min_unconnected_clearance_mm': fixed_output_pin_min_clearance,
            'fixed_output_shaft_closest': fixed_output_pin_closest,
        },
    }


def all_collision_audits(samples_continuous=1441, samples_watt=991):
    return {
        'watt': collision_audit('watt', samples_watt),
        'chebyshev_lambda': collision_audit('chebyshev_lambda', samples_continuous),
        'hoekens': collision_audit('hoekens', samples_continuous),
    }
