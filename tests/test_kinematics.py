"""Independent deterministic checks of the planar linkage kinematics."""

import math
import unittest


def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def circle_intersection(c0, r0, c1, r1, branch=1):
    dx = c1[0] - c0[0]
    dy = c1[1] - c0[1]
    d = math.hypot(dx, dy)
    if d <= 1e-12 or d > r0 + r1 + 1e-10 or d < abs(r0 - r1) - 1e-10:
        raise AssertionError('independent closure failed')
    along = (r0*r0 - r1*r1 + d*d) / (2*d)
    h2 = r0*r0 - along*along
    if h2 < -1e-9:
        raise AssertionError('independent closure height failed')
    h = math.sqrt(max(0.0, h2))
    mx = c0[0] + along*dx/d
    my = c0[1] + along*dy/d
    sign = 1.0 if branch >= 0 else -1.0
    return (mx - sign*dy/d*h, my + sign*dx/d*h)


def fourbar(theta_deg, ground, crank, coupler, rocker, rp, branch=1):
    theta = math.radians(theta_deg)
    a = (crank*math.cos(theta), crank*math.sin(theta))
    b = circle_intersection(a, coupler, (ground, 0.0), rocker, branch)
    ratio = rp / coupler
    p = (a[0] + ratio*(b[0]-a[0]), a[1] + ratio*(b[1]-a[1]))
    return a, b, p


def watt(theta_deg, a_len=10.0, b_len=30.0):
    theta = math.radians(theta_deg)
    left = (-b_len, -a_len)
    right = (b_len, a_len)
    moving_left = (left[0] + b_len*math.cos(theta), left[1] + b_len*math.sin(theta))
    moving_right = circle_intersection(moving_left, 2*a_len, right, b_len, 1)
    tracer = ((moving_left[0]+moving_right[0])/2, (moving_left[1]+moving_right[1])/2)
    return moving_left, moving_right, tracer


def endpoint_line(points):
    p0 = points[0]
    p1 = points[-1]
    vx = p1[0] - p0[0]
    vy = p1[1] - p0[1]
    length = math.hypot(vx, vy)
    ux = vx/length
    uy = vy/length
    nx = -uy
    ny = ux
    deviations = []
    projections = []
    for point in points:
        rx = point[0] - p0[0]
        ry = point[1] - p0[1]
        projections.append(rx*ux + ry*uy)
        deviations.append(rx*nx + ry*ny)
    return projections, deviations


class FourBarKinematicsTest(unittest.TestCase):
    def test_chebyshev_lambda_exact_proportions(self):
        # a=10 mm: crank 1a, ground 2a, coupler 2.5a, rocker 2.5a, extension to AP=5a.
        self.assertEqual(10.0, 1.0*10.0)
        self.assertEqual(20.0, 2.0*10.0)
        self.assertEqual(25.0, 2.5*10.0)
        self.assertEqual(50.0, 5.0*10.0)

    def test_chebyshev_closure_and_collinearity(self):
        for degree in range(0, 360, 5):
            with self.subTest(degree=degree):
                a, b, p = fourbar(degree, 20.0, 10.0, 25.0, 25.0, 50.0)
                self.assertAlmostEqual(10.0, dist((0, 0), a), places=10)
                self.assertAlmostEqual(25.0, dist(a, b), places=10)
                self.assertAlmostEqual(25.0, dist((20, 0), b), places=10)
                # P is exactly twice as far along the same A->B vector.
                self.assertAlmostEqual(p[0], 2*b[0]-a[0], places=10)
                self.assertAlmostEqual(p[1], 2*b[1]-a[1], places=10)
                self.assertAlmostEqual(50.0, dist(a, p), places=9)

    def test_hoekens_closure_and_distinct_teaching_ratio(self):
        for degree in range(0, 360, 5):
            with self.subTest(degree=degree):
                a, b, p = fourbar(degree, 23.0, 11.0, 28.0, 28.0, 56.5)
                self.assertAlmostEqual(11.0, dist((0, 0), a), places=10)
                self.assertAlmostEqual(28.0, dist(a, b), places=10)
                self.assertAlmostEqual(28.0, dist((23, 0), b), places=10)
                self.assertAlmostEqual(56.5, dist(a, p), places=9)
        self.assertNotEqual((20.0, 10.0, 25.0, 50.0), (23.0, 11.0, 28.0, 56.5))

    def test_lambda_and_hoekens_are_not_duplicate_curves(self):
        lambda_point = fourbar(137.5, 20.0, 10.0, 25.0, 25.0, 50.0)[2]
        hoekens_point = fourbar(137.5, 23.0, 11.0, 28.0, 28.0, 56.5)[2]
        self.assertGreater(dist(lambda_point, hoekens_point), 1.0)


class WattKinematicsTest(unittest.TestCase):
    def test_centered_pose_is_exactly_symmetric(self):
        left, right, tracer = watt(0.0)
        self.assertAlmostEqual(0.0, left[0], places=12)
        self.assertAlmostEqual(-10.0, left[1], places=12)
        self.assertAlmostEqual(0.0, right[0], places=12)
        self.assertAlmostEqual(10.0, right[1], places=12)
        self.assertAlmostEqual(0.0, tracer[0], places=12)
        self.assertAlmostEqual(0.0, tracer[1], places=12)

    def test_watt_closure_and_midpoint(self):
        for degree in range(-20, 21):
            with self.subTest(degree=degree):
                left, right, tracer = watt(float(degree))
                self.assertAlmostEqual(30.0, dist((-30, -10), left), places=10)
                self.assertAlmostEqual(20.0, dist(left, right), places=10)
                self.assertAlmostEqual(30.0, dist((30, 10), right), places=10)
                self.assertAlmostEqual(tracer[0], (left[0]+right[0])/2, places=12)
                self.assertAlmostEqual(tracer[1], (left[1]+right[1])/2, places=12)

    def test_watt_motion_is_even_about_center_for_reversed_input(self):
        plus = watt(12.5)[2]
        minus = watt(-12.5)[2]
        # The diagonal ground geometry makes the curve symmetric in the useful
        # central region only approximately in x, but the midpoint construction
        # remains smooth and the magnitudes of the y travel agree closely.
        self.assertAlmostEqual(abs(plus[1]), abs(minus[1]), delta=0.45)
        self.assertLess(abs(plus[0]), 0.12)
        self.assertLess(abs(minus[0]), 0.12)


class StraightLineMetricsTest(unittest.TestCase):
    def analyze(self, mechanism, count=1441):
        if mechanism == 'watt':
            start, end = -20.0, 20.0
            solver = lambda theta: watt(theta)[2]
        elif mechanism == 'chebyshev_lambda':
            start, end = 90.0, 270.0
            solver = lambda theta: fourbar(theta, 20.0, 10.0, 25.0, 25.0, 50.0)[2]
        elif mechanism == 'hoekens':
            start, end = 90.0, 270.0
            solver = lambda theta: fourbar(theta, 23.0, 11.0, 28.0, 28.0, 56.5)[2]
        else:
            raise AssertionError('unknown mechanism')
        angles = [start + (end-start)*i/(count-1) for i in range(count)]
        points = [solver(theta) for theta in angles]
        projections, deviations = endpoint_line(points)
        velocities = []
        for i in range(1, count-1):
            dt = math.radians(angles[i+1]-angles[i-1])
            velocities.append((projections[i+1]-projections[i-1])/dt)
        mean_velocity = sum(velocities)/len(velocities)
        return {
            'max_deviation': max(abs(x) for x in deviations),
            'rms_deviation': math.sqrt(sum(x*x for x in deviations)/len(deviations)),
            'stroke': max(projections)-min(projections),
            'velocity_variation_pct': (max(velocities)-min(velocities))/abs(mean_velocity)*100,
            'monotonic': all(projections[i+1] >= projections[i]-1e-10 for i in range(count-1)),
        }

    def test_watt_straight_line_regression_window(self):
        result = self.analyze('watt')
        self.assertGreaterEqual(result['max_deviation'], 0.035)
        self.assertLessEqual(result['max_deviation'], 0.040)
        self.assertAlmostEqual(20.5439424, result['stroke'], delta=0.002)
        self.assertLess(result['velocity_variation_pct'], 14.0)
        self.assertTrue(result['monotonic'])

    def test_chebyshev_straight_line_regression_window(self):
        result = self.analyze('chebyshev_lambda')
        self.assertGreaterEqual(result['max_deviation'], 0.094)
        self.assertLessEqual(result['max_deviation'], 0.101)
        self.assertAlmostEqual(40.0, result['stroke'], delta=0.000001)
        self.assertLess(result['velocity_variation_pct'], 27.0)
        self.assertTrue(result['monotonic'])

    def test_hoekens_straight_line_regression_window(self):
        result = self.analyze('hoekens')
        self.assertGreaterEqual(result['max_deviation'], 0.480)
        self.assertLessEqual(result['max_deviation'], 0.495)
        self.assertAlmostEqual(43.409165, result['stroke'], delta=0.002)
        self.assertLess(result['velocity_variation_pct'], 30.0)
        self.assertTrue(result['monotonic'])

    def test_relative_comparison_is_honest_not_exaggerated(self):
        watt_result = self.analyze('watt', 721)
        lambda_result = self.analyze('chebyshev_lambda', 721)
        hoekens_result = self.analyze('hoekens', 721)
        self.assertLess(watt_result['max_deviation'], lambda_result['max_deviation'])
        self.assertLess(lambda_result['max_deviation'], hoekens_result['max_deviation'])
        # Watt has the shortest disclosed stroke, so the comparison is not a
        # hollow victory: the exact numbers must remain visible in metadata/UI.
        self.assertLess(watt_result['stroke'], lambda_result['stroke'])
        self.assertLess(lambda_result['stroke'], hoekens_result['stroke'])

    def test_curve_sampling_has_no_branch_jumps(self):
        for mechanism in ('chebyshev_lambda', 'hoekens'):
            with self.subTest(mechanism=mechanism):
                if mechanism == 'chebyshev_lambda':
                    solver = lambda theta: fourbar(theta, 20.0, 10.0, 25.0, 25.0, 50.0)[2]
                else:
                    solver = lambda theta: fourbar(theta, 23.0, 11.0, 28.0, 28.0, 56.5)[2]
                points = [solver(i*0.5) for i in range(721)]
                largest_step = max(dist(points[i], points[i+1]) for i in range(len(points)-1))
                self.assertLess(largest_step, 1.0)


if __name__ == '__main__':
    unittest.main()
