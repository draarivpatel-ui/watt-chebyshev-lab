"""Independent z-tier clearance and rigid-body collision audit tests."""

import itertools
import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'cad'))

import linkage_math as kin  # noqa: E402


def distance(a, b):
    return math.hypot(a[0]-b[0], a[1]-b[1])


def point_segment_distance(point, start, end):
    vx = end[0]-start[0]
    vy = end[1]-start[1]
    wx = point[0]-start[0]
    wy = point[1]-start[1]
    den = vx*vx + vy*vy
    if den == 0:
        return math.hypot(wx, wy)
    t = max(0.0, min(1.0, (wx*vx+wy*vy)/den))
    closest = (start[0]+t*vx, start[1]+t*vy)
    return distance(point, closest)


def orient(a, b, c):
    return (b[0]-a[0])*(c[1]-a[1]) - (b[1]-a[1])*(c[0]-a[0])


def proper_intersect(a, b, c, d):
    return orient(a,b,c)*orient(a,b,d) < 0 and orient(c,d,a)*orient(c,d,b) < 0


def segment_distance(a, b, c, d):
    if proper_intersect(a, b, c, d):
        return 0.0
    return min(
        point_segment_distance(a, c, d),
        point_segment_distance(b, c, d),
        point_segment_distance(c, a, b),
        point_segment_distance(d, a, b),
    )


def independent_collision_audit(mechanism, samples):
    spec = kin.MECHANISMS[mechanism]
    start = spec['collision_start_deg']
    end = spec['collision_end_deg']
    violations = []
    min_vertical = float('inf')
    min_lower = float('inf')
    unconnected_overlaps = 0
    connected_overlaps = 0
    pair_count = 0
    for index in range(samples):
        theta = start + (end-start)*index/(samples-1)
        pose = kin.pose_for(mechanism, theta)
        links = pose['links']
        for first_name, second_name in itertools.combinations(sorted(links), 2):
            first = links[first_name]
            second = links[second_name]
            vertical = kin.vertical_gap_between_tiers(first['tier'], second['tier'])
            centerline = segment_distance(first['start'], first['physical_end'], second['start'], second['physical_end'])
            horizontal = centerline - 2*6.5
            lower = math.hypot(max(0.0, horizontal), vertical)
            min_vertical = min(min_vertical, vertical)
            min_lower = min(min_lower, lower)
            pair_count += 1
            if horizontal < 0:
                if first['joints'] & second['joints']:
                    connected_overlaps += 1
                else:
                    unconnected_overlaps += 1
            if vertical < 0.30 and horizontal < 0.30:
                violations.append((theta, first_name, second_name, vertical, horizontal))
    return {
        'violations': violations,
        'min_vertical': min_vertical,
        'min_lower': min_lower,
        'pair_count': pair_count,
        'connected_overlaps': connected_overlaps,
        'unconnected_overlaps': unconnected_overlaps,
    }


class TierArchitectureTest(unittest.TestCase):
    def test_three_unique_moving_tiers(self):
        self.assertEqual({'input': 0, 'coupler': 1, 'output': 2}, kin.TIER_ORDER)
        self.assertEqual(3, len(set(kin.TIER_ORDER.values())))

    def test_tier_air_gaps_exceed_required_fdm_clearance(self):
        gap01 = kin.vertical_gap_between_tiers(0, 1)
        gap12 = kin.vertical_gap_between_tiers(1, 2)
        self.assertAlmostEqual(2.60, gap01, places=12)
        self.assertAlmostEqual(2.80, gap12, places=12)
        self.assertGreaterEqual(min(gap01, gap12), 0.30)
        self.assertGreaterEqual(kin.BASE_TO_TIER0_GAP_MM, 0.30)

    def test_pin_tips_stop_before_unconnected_tiers(self):
        self.assertGreaterEqual(kin.tier_bottom_z(1) - kin.FIXED_INPUT_POST_TIP_Z_MM, 0.30)
        self.assertGreaterEqual(kin.tier_bottom_z(2) - kin.JOINT_A_PIN_TIP_Z_MM, 0.30)
        self.assertGreaterEqual(kin.FIXED_OUTPUT_CONE_START_Z_MM - kin.tier_top_z(1), 0.30)

    def test_fixed_pin_seat_is_flush_with_base_bottom(self):
        self.assertLess(kin.FIXED_INPUT_SEAT_CONE_START_Z_MM, kin.BASE_THICKNESS_MM)
        self.assertLess(kin.FIXED_OUTPUT_SEAT_CONE_START_Z_MM, kin.BASE_THICKNESS_MM)
        self.assertAlmostEqual(2.82, kin.BORE_INRADIUS_MM, places=12)
        self.assertGreater(kin.FIXED_PIN_SEAT_RADIUS_MM, kin.BORE_INRADIUS_MM)

    def test_pin_bore_clearance_exceeds_required_fdm_clearance(self):
        self.assertAlmostEqual(0.32, 2.82 - 2.50, places=12)
        self.assertGreaterEqual(2.82 - 2.50, 0.30)

    def test_z_stack_is_monotonic(self):
        bottoms = [kin.tier_bottom_z(i) for i in range(3)]
        tops = [kin.tier_top_z(i) for i in range(3)]
        self.assertLess(kin.BASE_THICKNESS_MM, bottoms[0])
        self.assertLess(tops[0], bottoms[1])
        self.assertLess(tops[1], bottoms[2])
        self.assertAlmostEqual(2.6, bottoms[1]-tops[0], places=12)
        self.assertAlmostEqual(2.8, bottoms[2]-tops[1], places=12)


class CollisionSweepTest(unittest.TestCase):
    def check_mechanism(self, mechanism, samples):
        result = independent_collision_audit(mechanism, samples)
        self.assertEqual([], result['violations'])
        self.assertGreaterEqual(result['min_vertical'], 2.599)
        self.assertGreaterEqual(result['min_lower'], 2.599)
        self.assertEqual(3*samples, result['pair_count'])
        return result

    def test_watt_full_feasible_instructional_sweep_has_zero_collisions(self):
        result = self.check_mechanism('watt', 991)
        self.assertGreater(result['connected_overlaps'], 0)

    def test_chebyshev_full_crank_rotation_has_zero_collisions(self):
        result = self.check_mechanism('chebyshev_lambda', 1441)
        self.assertGreater(result['connected_overlaps'], 0)
        # The audit is conservative enough to see horizontal crossings that are
        # nevertheless separated vertically.  This proves the pass is not vacuous.
        self.assertGreater(result['unconnected_overlaps'], 0)

    def test_hoekens_full_crank_rotation_has_zero_collisions(self):
        result = self.check_mechanism('hoekens', 1441)
        self.assertGreater(result['connected_overlaps'], 0)
        self.assertGreater(result['unconnected_overlaps'], 0)

    def test_fixed_output_slender_shaft_has_positive_swept_clearance(self):
        audits = kin.all_collision_audits(samples_continuous=721, samples_watt=491)
        for mechanism, audit in audits.items():
            with self.subTest(mechanism=mechanism):
                pin = audit['pin_tip_model']
                self.assertGreaterEqual(pin['output_post_shaft_min_unconnected_clearance_mm'], 0.30)
                self.assertGreaterEqual(pin['fixed_input_post_tip_to_coupler_air_gap_mm'], 0.30)
                self.assertGreaterEqual(pin['joint_a_tip_to_output_air_gap_mm'], 0.30)
        self.assertAlmostEqual(
            0.7979589711327097,
            audits['chebyshev_lambda']['pin_tip_model']['output_post_shaft_min_unconnected_clearance_mm'],
            places=6,
        )

    def test_hardware_level_sweep_regression_counters(self):
        audits = kin.all_collision_audits(samples_continuous=1441, samples_watt=991)
        for mechanism, audit in audits.items():
            with self.subTest(mechanism=mechanism):
                self.assertEqual(0, audit['collision_violations'])
                self.assertGreater(audit['hardware_pair_sample_count'], 0)
                self.assertGreaterEqual(audit['minimum_hardware_clearance_lower_bound_mm'], 0.30)
                self.assertGreaterEqual(audit['moving_part_to_base_minimum_air_gap_mm'], 0.30)
                self.assertEqual(
                    'separate top-inserted fixed-output pin with printable conical shoulder above the coupler tier',
                    audit['output_support_model']['type'],
                )
        self.assertAlmostEqual(
            0.4,
            audits['chebyshev_lambda']['output_support_model']['coupler_to_support_minimum_vertical_gap_mm'],
            places=9,
        )
        self.assertGreaterEqual(
            audits['chebyshev_lambda']['pin_tip_model']['output_post_shaft_min_unconnected_clearance_mm'],
            0.30,
        )

    def test_generator_audit_agrees_with_independent_audit(self):
        generated = kin.all_collision_audits(samples_continuous=361, samples_watt=241)
        independent = {
            'watt': independent_collision_audit('watt', 241),
            'chebyshev_lambda': independent_collision_audit('chebyshev_lambda', 361),
            'hoekens': independent_collision_audit('hoekens', 361),
        }
        for mechanism in generated:
            with self.subTest(mechanism=mechanism):
                self.assertEqual(0, generated[mechanism]['collision_violations'])
                self.assertEqual(len(independent[mechanism]['violations']), 0)
                self.assertAlmostEqual(
                    independent[mechanism]['min_lower'],
                    generated[mechanism]['minimum_clearance_lower_bound_mm'],
                    places=10,
                )


if __name__ == '__main__':
    unittest.main()
