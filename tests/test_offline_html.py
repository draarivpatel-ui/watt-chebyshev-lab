"""Offline HTML5 studio structure, CSP, and feature coverage tests."""

import html.parser
import re
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
INDEX = ROOT / 'index.html'


class HtmlInventoryParser(html.parser.HTMLParser):
    def __init__(self):
        super().__init__()
        self.tags = []
        self.ids = set()
        self.scripts = []
        self.links = []
        self.canvases = []
        self.buttons = []

    def handle_starttag(self, tag, attrs):
        attrs = dict(attrs)
        self.tags.append((tag, attrs))
        if 'id' in attrs:
            self.ids.add(attrs['id'])
        if tag == 'script':
            self.scripts.append(attrs)
        if tag == 'link':
            self.links.append(attrs)
        if tag == 'canvas':
            self.canvases.append(attrs)
        if tag == 'button':
            self.buttons.append(attrs)


HTML_TEXT = INDEX.read_text(encoding='utf-8')
PARSER = HtmlInventoryParser()
PARSER.feed(HTML_TEXT)

SOCIAL_META_RE = re.compile(r'<meta\s+(?:property="og:|name="twitter:)[^>]*>')
OWN_URL_RE = r'^https://aariv\.xyz/watt-chebyshev-lab/(?:docs/og-preview\.png)?$'


class OfflineHygieneTest(unittest.TestCase):
    def test_index_is_single_html_document_with_inline_script(self):
        self.assertTrue(HTML_TEXT.lstrip().lower().startswith('<!doctype html>'))
        self.assertEqual(1, len(PARSER.scripts))
        self.assertNotIn('src', PARSER.scripts[0])
        self.assertIn('<canvas', HTML_TEXT)

    def test_no_external_styles_scripts_images_or_fonts(self):
        self.assertEqual([], PARSER.links)
        forbidden_patterns = (
            '<script src', '<img src', '@import', 'url(http', 'fonts.googleapis',
            'cdn.', 'unpkg', 'jsdelivr', 'fetch(', 'XMLHttpRequest', 'WebSocket',
            'EventSource', 'sendBeacon', 'import(', 'require(',
        )
        for token in forbidden_patterns:
            self.assertNotIn(token, HTML_TEXT)

    def test_only_url_token_is_svg_xml_namespace_not_a_network_dependency(self):
        # Social preview tags name this repo's own public page and card. They
        # are metadata for link unfurling, never fetched by the page, and they
        # are the only tags allowed to hold a URL: each holds at most one, and
        # any URL it holds must be this repo's own address.
        social_tags = SOCIAL_META_RE.findall(HTML_TEXT)
        self.assertGreater(len(social_tags), 0)
        for tag in social_tags:
            urls = re.findall(r'https?://[^\s\"\'<>]+', tag)
            self.assertLessEqual(len(urls), 1, tag)
            for url in urls:
                self.assertRegex(url, OWN_URL_RE)
        urls = re.findall(r'https?://[^\s\"\'<>]+', SOCIAL_META_RE.sub('', HTML_TEXT))
        self.assertEqual(['http://www.w3.org/2000/svg'], urls)

    def test_content_security_policy_disables_network_connections(self):
        self.assertIn("connect-src 'none'", HTML_TEXT)
        self.assertIn("object-src 'none'", HTML_TEXT)
        self.assertIn("form-action 'none'", HTML_TEXT)

    def test_no_external_deployment_or_submission_calls(self):
        for token in ('instructables.com', 'submittable', 'formaction', 'navigator.share', 'mailto:'):
            self.assertNotIn(token.lower(), HTML_TEXT.lower())


class StudioFeatureTest(unittest.TestCase):
    def test_required_canvases_exist(self):
        canvas_ids = {attrs.get('id') for attrs in PARSER.canvases}
        self.assertEqual({'linkageCanvas', 'errorCanvas', 'comparisonCanvas'}, canvas_ids)

    def test_required_controls_exist(self):
        required = {
            'mechanismSelect', 'angleSlider', 'speedSlider', 'magnificationSlider',
            'playPauseButton', 'resetTraceButton', 'demoButton', 'cancelDemoButton',
            'exportSvgButton', 'demoProgress', 'statusLine',
        }
        self.assertTrue(required.issubset(PARSER.ids), required - PARSER.ids)

    def test_three_required_mechanisms_are_present(self):
        for token in ('watt', 'chebyshev_lambda', 'hoekens'):
            self.assertIn(token, HTML_TEXT)
        self.assertIn('Chebyshev lambda 1:2:2.5:2.5', HTML_TEXT)
        self.assertIn('Hoekens velocity-oriented variant', HTML_TEXT)
        self.assertIn('Watt midpoint linkage', HTML_TEXT)

    def test_exact_circle_intersection_math_is_embedded(self):
        for token in ('circleIntersection', 'fourbarPose', 'wattPose', 'couplerPointMm: 50', 'couplerPointMm: 56.5', 'couplerHalfMm: 10', 'outerBarMm: 30'):
            self.assertIn(token, HTML_TEXT)

    def test_metrics_are_implemented_in_mm_and_percent(self):
        for token in ('maxAbsDeviationMm', 'rmsDeviationMm', 'strokeProjectionMm', 'velocityVariationPct', 'velocityMinMmPerRad', 'velocityMaxMmPerRad'):
            self.assertIn(token, HTML_TEXT)

    def test_comparison_uses_same_1441_sample_count_and_precision_as_python_audit(self):
        self.assertIn('ANALYSIS_SAMPLE_COUNT = 1441', HTML_TEXT)
        self.assertIn('analyzeMechanism(id, ANALYSIS_SAMPLE_COUNT)', HTML_TEXT)
        self.assertIn('1,441 endpoint-inclusive input samples', HTML_TEXT)
        self.assertNotIn('analyzeMechanism(id, 721)', HTML_TEXT)
        for token in ('fmtPct(watt.velocityVariationPct, 4)', 'fmtPct(cheb.velocityVariationPct, 4)', 'fmtPct(hoek.velocityVariationPct, 4)'):
            self.assertIn(token, HTML_TEXT)

    def test_judge_demo_has_30_seconds_cancel_and_replay(self):
        self.assertIn('Start 30 s judge demo', HTML_TEXT)
        self.assertIn('Cancel demo', HTML_TEXT)
        self.assertIn('Replay 30 s judge demo', HTML_TEXT)
        self.assertIn('elapsed >= 30', HTML_TEXT)
        self.assertIn('Math.floor(elapsed/10)', HTML_TEXT)
        self.assertIn('cancelDemo', HTML_TEXT)

    def test_svg_export_is_local_and_includes_metrics(self):
        self.assertIn('data:image/svg+xml;charset=utf-8', HTML_TEXT)
        self.assertIn('wattchebyshev_', HTML_TEXT)
        self.assertIn('_coupler.svg', HTML_TEXT)
        self.assertIn('max deviation', HTML_TEXT)
        self.assertIn('velocity variation', HTML_TEXT)

    def test_mobile_grid_and_reduced_motion_hardening_are_present(self):
        self.assertIn('.studio>*{min-width:0}', HTML_TEXT)
        self.assertIn('select,input[type=range]{width:100%;min-width:0}', HTML_TEXT)
        self.assertIn("prefers-reduced-motion: reduce", HTML_TEXT)
        self.assertIn('playing: !reducedMotionQuery.matches', HTML_TEXT)

    def test_physical_claim_boundary_is_visible(self):
        self.assertIn('CAD render and deterministic math audit only', HTML_TEXT)
        self.assertIn('Neither artifact proves print fit', HTML_TEXT)
        self.assertIn('no network calls', HTML_TEXT.lower())


if __name__ == '__main__':
    unittest.main()
