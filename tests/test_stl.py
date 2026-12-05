"""Binary STL validity, determinism, bed-fit, and CAD metadata tests."""

import hashlib
import json
import math
import struct
import subprocess
import sys
import unittest
from pathlib import Path

from cad import generate_watt_chebyshev as generator

ROOT = Path(__file__).resolve().parents[1]
CAD = ROOT / 'cad'
GENERATOR = CAD / 'generate_watt_chebyshev.py'

STL_FILES = (
    'wattchebyshev_indexed_baseplate.stl',
    'wattchebyshev_link_arm_print_plate.stl',
    'wattchebyshev_snap_pin_print_plate.stl',
    'wattchebyshev_watt_z_tier_assembly_preview.stl',
    'wattchebyshev_chebyshev_lambda_z_tier_assembly_preview.stl',
    'wattchebyshev_hoekens_z_tier_assembly_preview.stl',
)


def run_generator():
    result = subprocess.run(
        [sys.executable, str(GENERATOR)],
        cwd=str(ROOT),
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        universal_newlines=True,
    )
    if result.returncode != 0:
        raise RuntimeError('generator failed\nSTDOUT:\n%s\nSTDERR:\n%s' % (result.stdout, result.stderr))
    return result


GENERATION = run_generator()
DIMENSIONS = json.loads((CAD / 'dimensions.json').read_text(encoding='ascii'))


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read_binary_stl(path):
    data = path.read_bytes()
    if len(data) < 84 or (len(data)-84) % 50:
        raise AssertionError(path.name + ' has invalid binary STL length')
    declared = struct.unpack('<I', data[80:84])[0]
    actual = (len(data)-84)//50
    if declared != actual:
        raise AssertionError(path.name + ' declares %d triangles but contains %d' % (declared, actual))
    triangles = []
    offset = 84
    for _ in range(declared):
        normal = struct.unpack_from('<3f', data, offset)
        offset += 12
        vertices = []
        for _ in range(3):
            vertices.append(struct.unpack_from('<3f', data, offset))
            offset += 12
        attribute = struct.unpack_from('<H', data, offset)[0]
        offset += 2
        triangles.append({'normal': normal, 'vertices': vertices, 'attribute': attribute})
    if offset != len(data):
        raise AssertionError(path.name + ' has trailing bytes')
    return {'path': path, 'data': data, 'count': declared, 'triangles': triangles}


def sub(a, b):
    return (a[0]-b[0], a[1]-b[1], a[2]-b[2])


def cross(a, b):
    return (
        a[1]*b[2] - a[2]*b[1],
        a[2]*b[0] - a[0]*b[2],
        a[0]*b[1] - a[1]*b[0],
    )


def norm(v):
    return math.sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2])


def triangle_signed_volume(vertices):
    a, b, c = vertices
    return (a[0]*(b[1]*c[2]-b[2]*c[1]) - a[1]*(b[0]*c[2]-b[2]*c[0]) + a[2]*(b[0]*c[1]-b[1]*c[0]))/6.0


def stl_volume(stl):
    return sum(triangle_signed_volume(item['vertices']) for item in stl['triangles'])


def stl_bounds(stl):
    xs, ys, zs = [], [], []
    for item in stl['triangles']:
        for vertex in item['vertices']:
            xs.append(vertex[0]); ys.append(vertex[1]); zs.append(vertex[2])
    return (min(xs), max(xs)), (min(ys), max(ys)), (min(zs), max(zs))




def shell_signed_volumes(stl):
    adjacency = {}
    vertices = set()
    for item in stl['triangles']:
        for index in range(3):
            a = item['vertices'][index]
            b = item['vertices'][(index + 1) % 3]
            vertices.add(a)
            vertices.add(b)
            adjacency.setdefault(a, set()).add(b)
            adjacency.setdefault(b, set()).add(a)
    volumes = []
    seen = set()
    for vertex in vertices:
        if vertex in seen:
            continue
        stack = [vertex]
        seen.add(vertex)
        component = set()
        while stack:
            current = stack.pop()
            component.add(current)
            for neighbor in adjacency[current]:
                if neighbor not in seen:
                    seen.add(neighbor)
                    stack.append(neighbor)
        volume = sum(
            triangle_signed_volume(item['vertices'])
            for item in stl['triangles']
            if item['vertices'][0] in component
        )
        volumes.append(volume)
    return volumes

def shell_count(stl):
    adjacency = {}
    vertices = set()
    for item in stl['triangles']:
        for index in range(3):
            a = item['vertices'][index]
            b = item['vertices'][(index + 1) % 3]
            vertices.add(a)
            vertices.add(b)
            adjacency.setdefault(a, set()).add(b)
            adjacency.setdefault(b, set()).add(a)
    seen = set()
    count = 0
    for vertex in vertices:
        if vertex in seen:
            continue
        count += 1
        stack = [vertex]
        seen.add(vertex)
        while stack:
            current = stack.pop()
            for neighbor in adjacency[current]:
                if neighbor not in seen:
                    seen.add(neighbor)
                    stack.append(neighbor)
    return count


def bed_and_overhang_metrics(stl):
    zmin = min(vertex[2] for item in stl['triangles'] for vertex in item['vertices'])
    bed_area = 0.0
    unsupported_overhang_area = 0.0
    for item in stl['triangles']:
        a, b, c = item['vertices']
        geometric = cross(sub(b, a), sub(c, a))
        length = norm(geometric)
        area = length / 2.0
        if length <= 0.0:
            continue
        nz = geometric[2] / length
        at_bed = all(abs(vertex[2] - zmin) <= 1.0e-5 for vertex in item['vertices'])
        if nz < 0.0 and at_bed:
            bed_area += area
        elif nz < 0.0:
            horizontal = math.hypot(geometric[0] / length, geometric[1] / length)
            overhang_deg = math.degrees(math.atan2(-nz, horizontal))
            if overhang_deg > 45.0 + 1.0e-7:
                unsupported_overhang_area += area
    return zmin, bed_area, unsupported_overhang_area


class StlFileFrameTest(unittest.TestCase):
    def test_exact_expected_stl_set_exists(self):
        actual = sorted(path.name for path in CAD.glob('wattchebyshev_*.stl'))
        self.assertEqual(sorted(STL_FILES), actual)

    def test_generator_stdout_is_json_success_summary(self):
        summary = json.loads(GENERATION.stdout)
        self.assertEqual('ok', summary['status'])
        self.assertEqual(6, summary['stl_count'])
        self.assertEqual(0, summary['collision_violations']['watt'])
        self.assertEqual(0, summary['collision_violations']['chebyshev_lambda'])
        self.assertEqual(0, summary['collision_violations']['hoekens'])

    def test_binary_frame_byte_count_and_attributes(self):
        for filename in STL_FILES:
            with self.subTest(filename=filename):
                stl = read_binary_stl(CAD / filename)
                self.assertEqual(len(stl['data']), 84 + stl['count']*50)
                self.assertGreater(stl['count'], 100)
                self.assertTrue(all(item['attribute'] == 0 for item in stl['triangles']))

    def test_no_nan_or_degenerate_triangles(self):
        for filename in STL_FILES:
            with self.subTest(filename=filename):
                stl = read_binary_stl(CAD / filename)
                for item in stl['triangles']:
                    values = list(item['normal']) + [v for vertex in item['vertices'] for v in vertex]
                    self.assertTrue(all(math.isfinite(value) for value in values))
                    a, b, c = item['vertices']
                    area2 = norm(cross(sub(b, a), sub(c, a)))
                    self.assertGreater(area2, 1e-10)

    def test_stored_normals_match_vertex_winding(self):
        for filename in STL_FILES:
            with self.subTest(filename=filename):
                stl = read_binary_stl(CAD / filename)
                for item in stl['triangles']:
                    a, b, c = item['vertices']
                    geometric = cross(sub(b, a), sub(c, a))
                    length = norm(geometric)
                    self.assertGreater(length, 0.0)
                    unit = tuple(component/length for component in geometric)
                    stored_length = norm(item['normal'])
                    self.assertAlmostEqual(1.0, stored_length, delta=2e-6)
                    dot = sum(stored*actual for stored, actual in zip(item['normal'], unit))
                    self.assertGreater(dot, 0.9999)

    def test_every_edge_is_manifold_and_oppositely_oriented(self):
        for filename in STL_FILES:
            with self.subTest(filename=filename):
                stl = read_binary_stl(CAD / filename)
                undirected = {}
                directed = {}
                for item in stl['triangles']:
                    vertices = item['vertices']
                    for index in range(3):
                        a = vertices[index]
                        b = vertices[(index+1)%3]
                        key = (a, b) if a <= b else (b, a)
                        undirected[key] = undirected.get(key, 0) + 1
                        directed[(a, b)] = directed.get((a, b), 0) + 1
                bad = [edge for edge, count in undirected.items() if count != 2]
                self.assertEqual([], bad[:5], '%d non-manifold edges' % len(bad))
                for edge in directed:
                    self.assertEqual(1, directed.get((edge[1], edge[0]), 0), 'oriented boundary edge')


class DirectBinaryStlRegressionTest(unittest.TestCase):
    def test_exact_connected_shell_count_per_physical_part(self):
        expected = {
            'wattchebyshev_indexed_baseplate.stl': 1,
            'wattchebyshev_link_arm_print_plate.stl': 9,
            'wattchebyshev_snap_pin_print_plate.stl': 14,
            'wattchebyshev_watt_z_tier_assembly_preview.stl': 4,
            'wattchebyshev_chebyshev_lambda_z_tier_assembly_preview.stl': 4,
            'wattchebyshev_hoekens_z_tier_assembly_preview.stl': 4,
        }
        for filename, count in expected.items():
            with self.subTest(filename=filename):
                stl = read_binary_stl(CAD / filename)
                self.assertEqual(count, shell_count(stl))
                for volume in shell_signed_volumes(stl):
                    self.assertGreater(volume, 0.0)

    def test_printable_stls_have_real_bed_contact_and_zero_steep_overhang(self):
        for filename in STL_FILES[:3]:
            with self.subTest(filename=filename):
                zmin, bed_area, overhang_area = bed_and_overhang_metrics(read_binary_stl(CAD / filename))
                self.assertAlmostEqual(0.0, zmin, delta=1e-7)
                self.assertGreater(bed_area, 10.0)
                self.assertEqual(0.0, overhang_area)


class StlMetricsTest(unittest.TestCase):
    def test_positive_volume_matches_dimensions_json(self):
        for filename in STL_FILES:
            with self.subTest(filename=filename):
                parsed_volume = stl_volume(read_binary_stl(CAD / filename))
                documented = DIMENSIONS['stl_files'][filename]['signed_volume_mm3']
                self.assertGreater(parsed_volume, 0.0)
                self.assertAlmostEqual(documented, parsed_volume, delta=max(0.002, documented*3e-7))

    def test_all_stls_fit_180_mm_bed_and_stay_above_z0(self):
        for filename in STL_FILES:
            with self.subTest(filename=filename):
                xb, yb, zb = stl_bounds(read_binary_stl(CAD / filename))
                self.assertLessEqual(xb[1]-xb[0], 180.0)
                self.assertLessEqual(yb[1]-yb[0], 180.0)
                self.assertGreaterEqual(zb[0], -1e-7)
                documented = DIMENSIONS['stl_files'][filename]['bed_footprint_mm']
                self.assertAlmostEqual(documented[0], xb[1]-xb[0], delta=1e-4)
                self.assertAlmostEqual(documented[1], yb[1]-yb[0], delta=1e-4)

    def test_print_plate_stls_start_at_print_bed(self):
        for filename in STL_FILES[:3]:
            with self.subTest(filename=filename):
                _xb, _yb, zb = stl_bounds(read_binary_stl(CAD / filename))
                self.assertAlmostEqual(0.0, zb[0], delta=1e-7)

    def test_assembly_previews_are_marked_inspection_only(self):
        for filename in STL_FILES[3:]:
            with self.subTest(filename=filename):
                role = DIMENSIONS['stl_files'][filename]['role']
                self.assertIn('inspection-only', role)
                self.assertIn('do not print as one piece', role)


class CadLayoutTest(unittest.TestCase):
    def test_baseplate_index_holes_have_documented_exact_coordinates(self):
        holes = DIMENSIONS['baseplate']['pivot_holes_mm']
        self.assertEqual(10, len(holes))
        self.assertEqual([42.0, 47.0], holes['H1_input'])
        self.assertEqual([65.0, 47.0], holes['H2_output'])
        self.assertEqual([42.0, 60.0], holes['C1_input'])
        self.assertEqual([62.0, 60.0], holes['C2_output'])
        self.assertEqual([40.0, 70.0], holes['W1_input'])
        self.assertEqual([100.0, 90.0], holes['W2_output'])

    def test_baseplate_bore_spacing_leaves_material_web(self):
        validation = DIMENSIONS['baseplate']['index_hole_validation']
        self.assertGreaterEqual(validation['minimum_bore_edge_gap_mm'], 1.5)

    def test_index_grooves_are_recessed_not_raised(self):
        grooves = DIMENSIONS['baseplate']['index_grooves']
        self.assertEqual(20, len(grooves))
        self.assertTrue(all(groove['depth_mm'] == 0.35 for groove in grooves))
        self.assertLess(0.35, DIMENSIONS['baseplate']['thickness_mm'])

    def test_link_print_plate_loose_part_bounding_boxes_do_not_overlap(self):
        boxes = []
        for item in DIMENSIONS['link_print_plate']['layout']:
            self.assertEqual(0.0, item['rotation_deg'])
            start = item['hole_centers_mm'][0]
            length = item['total_length_mm']
            radius = 6.5
            boxes.append((item['part'], start[0]-radius, start[1]-radius, start[0]+length+radius, start[1]+radius))
        for index, first in enumerate(boxes):
            for second in boxes[index+1:]:
                overlap = not (first[3] <= second[1] or second[3] <= first[1] or first[4] <= second[2] or second[4] <= first[2])
                self.assertFalse(overlap, first[0] + ' overlaps ' + second[0])

    def test_extended_coupler_hole_positions_are_exact(self):
        geometry = DIMENSIONS['link_print_plate']['link_geometry']
        self.assertEqual([0.0, 25.0, 50.0], geometry['chebyshev_coupler']['hole_positions_mm'])
        self.assertEqual([0.0, 28.0, 56.5], geometry['hoekens_coupler']['hole_positions_mm'])
        self.assertEqual([0.0, 10.0, 20.0], geometry['watt_coupler']['hole_positions_mm'])

    def test_snap_pin_plate_contains_needed_pin_types_and_spacers(self):
        pin_data = DIMENSIONS['pin_print_plate']
        self.assertEqual(8, pin_data['pin_count'])
        self.assertEqual(6, pin_data['spacer_count'])
        self.assertAlmostEqual(0.32, pin_data['pin_radial_clearance_mm'], places=12)
        self.assertAlmostEqual(0.20, pin_data['snap_ridge_radial_interference_mm'], places=12)
        kinds = [item['kind'] for item in pin_data['layout']]
        self.assertIn('fixed_input', kinds)
        self.assertIn('fixed_output', kinds)
        self.assertIn('moving_joint', kinds)
        self.assertNotIn('tracer', kinds)
        self.assertIn('bore centers', pin_data['tracer_policy'])
        self.assertIn('never project below the base', pin_data['fixed_pivot_policy'])
        moving = [item for item in pin_data['layout'] if item['kind'].endswith('moving_joint')]
        self.assertEqual(4, len(moving))
        self.assertEqual({10.0}, set(item['shaft_top_z_mm'] for item in moving))
        self.assertEqual({40.0}, set(round(item['slot_width_deg'], 8) for item in moving))
        fixed = [item for item in pin_data['layout'] if item['kind'] in ('fixed_input', 'fixed_output')]
        self.assertEqual(4, len(fixed))
        self.assertEqual([10.8, 21.0], sorted(set(item['overall_height_mm'] for item in fixed)))
        spacer_heights = sorted(set(round(item['height_mm'], 8) for item in pin_data['spacer_layout']))
        self.assertEqual([2.6, 2.8], spacer_heights)
        joints = [item['joint'] for item in pin_data['per_joint_bill_of_materials']]
        self.assertEqual(['fixed input', 'moving joint A (input to coupler)', 'moving joint B (coupler to output)', 'fixed output'], joints)

    def test_dimensions_json_contains_no_absolute_local_paths(self):
        text = (CAD / 'dimensions.json').read_text(encoding='ascii')
        forbidden = ('/' + 'Users/', '\\' + 'Users\\', 'fleet/watt-chebyshev-lab')
        for token in forbidden:
            self.assertNotIn(token, text)

    def test_dimensions_json_uses_canonical_float_policy(self):
        text = (CAD / 'dimensions.json').read_text(encoding='ascii')
        self.assertIn('"float_canonicalization"', text)
        self.assertIn('"decimal_places": 10', text)
        self.assertEqual(0.0, generator.canonical_float(-1.0e-13))
        self.assertEqual(
            generator.canonical_float(4.558039027185571),
            generator.canonical_float(4.558039027185569),
        )

        def walk(value):
            if isinstance(value, dict):
                for item in value.values():
                    walk(item)
            elif isinstance(value, list):
                for item in value:
                    walk(item)
            elif isinstance(value, float):
                self.assertFalse(value == 0.0 and math.copysign(1.0, value) < 0.0)
                self.assertEqual(generator.canonical_float(value), value)

        walk(DIMENSIONS)

    def test_stl_regeneration_is_byte_deterministic(self):
        before = {filename: sha256(CAD / filename) for filename in STL_FILES}
        dimensions_before = sha256(CAD / 'dimensions.json')
        run_generator()
        after = {filename: sha256(CAD / filename) for filename in STL_FILES}
        dimensions_after = sha256(CAD / 'dimensions.json')
        self.assertEqual(before, after)
        self.assertEqual(dimensions_before, dimensions_after)


if __name__ == '__main__':
    unittest.main()
