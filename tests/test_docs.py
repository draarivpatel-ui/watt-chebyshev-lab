"""Documentation honesty, OpenSCAD reference, and repository hygiene tests."""

import json
import re
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
README = (ROOT / 'README.md').read_text(encoding='utf-8')
WORKSHEET = (ROOT / 'INSTRUCTABLES_WORKSHEET.md').read_text(encoding='utf-8')
SCAD = (ROOT / 'cad' / 'watt_chebyshev_reference.scad').read_text(encoding='ascii')
LICENSE_TEXT = (ROOT / 'LICENSE').read_text(encoding='utf-8')
THIRD_PARTY_NOTICES = (ROOT / 'THIRD_PARTY_NOTICES.md').read_text(encoding='utf-8')
DIMENSIONS = json.loads((ROOT / 'cad' / 'dimensions.json').read_text(encoding='ascii'))


class DocumentationHonestyTest(unittest.TestCase):
    def test_required_documents_exist_and_are_substantial(self):
        self.assertGreater(len(README), 5000)
        self.assertGreater(len(WORKSHEET), 4000)
        self.assertIn('WattChebyshevLab', README)
        self.assertIn('Made with Math', WORKSHEET)

    def test_no_fabricated_first_person_or_physical_success_claims(self):
        combined = (README + '\n' + WORKSHEET).lower()
        forbidden = (
            'i printed', 'we printed', 'my printer', 'our printer', 'successfully printed',
            'print came out', 'prints perfectly', 'works perfectly', 'fit perfectly',
            'guaranteed fit', 'proven on hardware', 'measured on the physical prototype',
            'i assembled', 'we assembled', 'as tested on', 'photo of my print',
        )
        for token in forbidden:
            self.assertNotIn(token, combined)

    def test_cad_render_only_boundary_is_explicit_in_both_documents(self):
        self.assertIn('CAD-render-only', README)
        self.assertIn('CAD-render-only', WORKSHEET)
        self.assertIn('no claim', README.lower())
        self.assertIn('no physical print claim', WORKSHEET.lower())

    def test_no_pii_or_hardcoded_local_paths(self):
        combined = README + '\n' + WORKSHEET
        forbidden = ('/' + 'Users/', '\\' + 'Users\\', 'fleet-work', 'fleet/watt-chebyshev-lab')
        for token in forbidden:
            self.assertNotIn(token, combined)
        self.assertIsNone(re.search(r'[A-Za-z0-9._%+-]+@[A-Za-z0-9.-]+\.[A-Za-z]{2,}', combined))
        self.assertIsNone(re.search(r'\b\d{3}[-. ]\d{3}[-. ]\d{4}\b', combined))

    def test_no_external_links_or_submission_instructions(self):
        combined = README + '\n' + WORKSHEET
        public_portfolio_url = 'https://aariv.xyz/watt-chebyshev-lab/'
        without_allowed_url = combined.replace(public_portfolio_url, '')
        self.assertIn(public_portfolio_url, README)
        self.assertIn(public_portfolio_url, WORKSHEET)
        self.assertNotIn('http://', without_allowed_url)
        self.assertNotIn('https://', without_allowed_url)
        self.assertNotIn('aariv.xyz', without_allowed_url)
        self.assertIn('not submitted, not registered, not published', WORKSHEET)
        self.assertIn('separate manual user decision', WORKSHEET)

    def test_public_portfolio_privacy_boundary_is_explicit(self):
        for document in (README, WORKSHEET):
            self.assertIn('public portfolio', document)
            self.assertIn('metadata only', document)
            self.assertIn('never fetched during offline use', document)
            self.assertIn('contact details, location, school, schedule, or a personal image', document)

    def test_documented_metrics_match_generated_dimensions(self):
        analyses = DIMENSIONS['kinematic_analyses']
        expected_rows = {
            'watt': ('0.037289 mm', '20.543942 mm', '13.0091%'),
            'chebyshev_lambda': ('0.097537 mm', '40.000000 mm', '26.2223%'),
            'hoekens': ('0.487416 mm', '43.409165 mm', '29.0511%'),
        }
        for mechanism, (deviation, stroke, velocity) in expected_rows.items():
            with self.subTest(mechanism=mechanism):
                self.assertAlmostEqual(float(deviation.split()[0]), analyses[mechanism]['max_abs_deviation_mm'], delta=0.000001)
                self.assertAlmostEqual(float(stroke.split()[0]), analyses[mechanism]['stroke_projection_mm'], delta=0.000001)
                self.assertIn(deviation, README)
                self.assertIn(deviation, WORKSHEET)
                self.assertIn(stroke, README)
                self.assertIn(stroke, WORKSHEET)
                self.assertIn(velocity, README)
                self.assertIn(velocity, WORKSHEET)

    def test_readme_stl_table_matches_generated_binary_stl_counts(self):
        for filename, metadata in DIMENSIONS['stl_files'].items():
            with self.subTest(filename=filename):
                self.assertIn(filename, README)
                count_text = format(metadata['triangles'], ',d')
                bytes_text = format(metadata['bytes'], ',d')
                self.assertIn(count_text, README)
                self.assertIn(bytes_text, README)

    def test_future_physical_steps_are_placeholders_not_results(self):
        self.assertIn('to be written only after real printing', WORKSHEET)
        self.assertIn('must not be filled with fabricated results', WORKSHEET)
        self.assertIn('Physical print completed and honestly documented', WORKSHEET)

    def test_mit_license_and_complete_earcut_notice_exist(self):
        self.assertIn('MIT License', LICENSE_TEXT)
        self.assertIn('Permission is hereby granted, free of charge', LICENSE_TEXT)
        self.assertIn('ISC License', THIRD_PARTY_NOTICES)
        self.assertIn('Copyright (c) 2026, Mapbox', THIRD_PARTY_NOTICES)
        self.assertIn('Permission to use, copy, modify, and/or distribute this software', THIRD_PARTY_NOTICES)
        self.assertIn('THE SOFTWARE IS PROVIDED "AS IS"', THIRD_PARTY_NOTICES)
        self.assertIn('LICENSE', README)
        self.assertIn('THIRD_PARTY_NOTICES.md', README)

    def test_hardware_architecture_docs_match_collision_model(self):
        self.assertIn('no pin flange protrudes below the base', README)
        self.assertIn('hardware-level audit', README)
        self.assertIn('zero rigid-body collision violations', README)
        self.assertIn('Per-joint bill of materials', README)
        self.assertIn('fixed-output pin is slender through the lower tiers', WORKSHEET)
        self.assertIn('zero collision violations', WORKSHEET)
        self.assertEqual(0, DIMENSIONS['collision_audits']['chebyshev_lambda']['collision_violations'])
        self.assertGreaterEqual(DIMENSIONS['collision_audits']['chebyshev_lambda']['minimum_hardware_clearance_lower_bound_mm'], 0.30)


class OpenScadReferenceTest(unittest.TestCase):
    def test_scad_reference_is_self_contained(self):
        for line in SCAD.splitlines():
            stripped = line.strip()
            self.assertFalse(stripped.startswith('include'), stripped)
            self.assertFalse(stripped.startswith('use'), stripped)
        self.assertNotIn('import(', SCAD)

    def test_scad_reference_contains_shared_dimensions(self):
        for token in ('base_w = 150', 'base_h = 110', 'base_t = 4', 'pin_radial_clearance = 0.32', 'function tier_z(tier)', 'boss_r = 6.5'):
            self.assertIn(token, SCAD)

    def test_scad_reference_contains_exact_hole_index(self):
        for token in ('["H1_input", 42, 47]', '["H2_output", 65, 47]', '["C1_input", 42, 60]', '["C2_output", 62, 60]', '["W1_input", 40, 70]', '["W2_output", 100, 90]'):
            self.assertIn(token, SCAD)

    def test_scad_reference_contains_exact_circle_intersection_and_assembly_modes(self):
        for token in ('function circle_intersection', 'function watt_b', 'function cheb_b', 'function hoek_b', 'assembly_watt', 'assembly_chebyshev', 'assembly_hoekens'):
            self.assertIn(token, SCAD)

    def test_scad_reference_discloses_python_authority(self):
        self.assertIn('authoritative deterministic STLs are generated by generate_watt_chebyshev.py', SCAD)
        self.assertIn('not print-in-place', SCAD)


class RepositoryHygieneTest(unittest.TestCase):
    def test_no_hidden_dependency_manifests_are_required(self):
        self.assertFalse((ROOT / 'requirements.txt').exists())
        self.assertFalse((ROOT / 'package.json').exists())
        self.assertFalse((ROOT / 'node_modules').exists())

    def test_generator_has_no_network_or_submission_modules(self):
        source = (ROOT / 'cad' / 'generate_watt_chebyshev.py').read_text(encoding='utf-8')
        for token in ('urllib', 'requests', 'socket', 'subprocess', 'instructables'):
            self.assertNotIn(token, source)

    def test_all_python_sources_use_only_standard_library_imports(self):
        allowed = {'itertools', 'json', 'math', 'struct', 'sys', 'pathlib', 'unittest', 'hashlib', 'html', 'html.parser', 're', 'subprocess'}
        for path in list((ROOT / 'cad').glob('*.py')) + list((ROOT / 'tests').glob('test_*.py')):
            for match in re.finditer(r'^(?:from|import)\s+([A-Za-z_][A-Za-z0-9_]*)', path.read_text(encoding='utf-8'), re.MULTILINE):
                module = match.group(1)
                if module in {'cad', 'mesh_core', 'linkage_math', 'tests'}:
                    continue
                self.assertIn(module, allowed, path.name + ' imports ' + module)


if __name__ == '__main__':
    unittest.main()
