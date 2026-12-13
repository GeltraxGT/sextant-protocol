"""Slice C demo tests: files exist, zero external resources,
required labels/controls. Stdlib only; no JS execution."""
import os
import re
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
HTML_PATH = os.path.join(ROOT, "web", "index.html")
JS_PATH = os.path.join(ROOT, "web", "sextant.js")


def read(path):
    with open(path, encoding="utf-8") as fh:
        return fh.read()


class DemoFiles(unittest.TestCase):
    def test_files_exist_and_nonempty(self):
        for path in (HTML_PATH, JS_PATH):
            self.assertTrue(os.path.isfile(path), path)
            self.assertGreater(os.path.getsize(path), 500, path)

    def test_no_external_resources(self):
        # Inline data: URIs (the favicon) are not external and must not
        # be flagged; strip them before scanning for external refs.
        for path in (HTML_PATH, JS_PATH):
            text = re.sub(r"""data:[^"'\s)]*""", "data:", read(path))
            self.assertNotRegex(text, r"https?://", path)
            self.assertNotRegex(text, r"""(?:src|href)\s*=\s*["']//""", path)
            self.assertNotRegex(text, r"@import|url\s*\(", path)
            self.assertNotRegex(
                text, r"\bfetch\s*\(|XMLHttpRequest|WebSocket|EventSource",
                path)

    def test_only_local_script_and_favicon(self):
        html = read(HTML_PATH)
        self.assertIn('<script src="sextant.js"></script>', html)
        self.assertRegex(html, r'<link rel="icon" href="data:,">')
        srcs = re.findall(r"""(?:src|href)\s*=\s*["']([^"']+)["']""", html)
        for src in srcs:
            self.assertTrue(
                src.startswith("data:") or src == "sextant.js", src)


class DemoLabelsAndControls(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.html = read(HTML_PATH)
        cls.js = read(JS_PATH)
        cls.both = cls.html + cls.js

    def test_labelled_simulation(self):
        self.assertRegex(self.html, r"(?i)simulation")
        self.assertIn("not real navigation", self.html)
        self.assertIn("not byte-identical", self.html)
        self.assertIn("not byte-identical", self.js.lower())

    def test_canvas_and_legend_in_words(self):
        self.assertIn('<canvas id="chart"', self.html)
        for phrase in ("solid line", "dashed line", "true track",
                       "estimated track", "sight lines", "error ellipse",
                       "dead-reckoning drift", "landmarks"):
            self.assertIn(phrase, self.html, phrase)

    def test_policy_toggle(self):
        for value in ("sextant", "gps", "directory"):
            self.assertIn('name="policy" value="%s"' % value, self.html)
            self.assertIn('"%s"' % value, self.js)

    def test_scenarios(self):
        for value in ("clear", "landmark-loss", "outage", "collinear"):
            self.assertIn('value="%s"' % value, self.html, value)
        for label in ("Clear", "Landmark loss", "Outage", "Collinear"):
            self.assertIn(label, self.html, label)

    def test_sliders(self):
        self.assertRegex(
            self.html,
            r'<input id="fixInterval" type="range"[^>]*min="\d+"[^>]*max="\d+"')
        self.assertRegex(
            self.html,
            r'<input id="noise" type="range"[^>]*min="0"[^>]*max="[\d.]+"')
        self.assertIn("Fix interval", self.html)
        self.assertIn("Bearing noise", self.html)

    def test_counters_and_status_in_words(self):
        for element_id in ("cTick", "cRms", "cErr", "cFixes", "cEllipse",
                           "cSigma", "cDist", "cVisible", "status"):
            self.assertIn('id="%s"' % element_id, self.html, element_id)
        for phrase in ("RMS error", "Fixes", "Ellipse size",
                       "Distance since fix"):
            self.assertIn(phrase, self.html, phrase)
        for phrase in ("dead reckoning", "no fix", "fix"):
            self.assertIn(phrase, self.js, phrase)
        self.assertIn('aria-live="polite"', self.html)

    def test_loading_keyboard_reduced_motion(self):
        self.assertIn('id="loading"', self.html)
        self.assertIn("Loading simulation", self.html)
        self.assertIn("prefers-reduced-motion", self.html)
        self.assertIn("prefers-reduced-motion", self.js)
        self.assertIn("keydown", self.js)
        for key in ("Keyboard", "<kbd>P</kbd>", "<kbd>S</kbd>",
                    "<kbd>R</kbd>"):
            self.assertIn(key, self.html, key)
        for element_id in ("playBtn", "stepBtn", "resetBtn"):
            self.assertIn('id="%s"' % element_id, self.html, element_id)

    def test_js_mirrors_core_rules(self):
        for phrase in ("fixFromSights", "takeSights", "deadReckon",
                       "ellipseMajor", "landmark-loss", "outage",
                       "collinear", "stale"):
            self.assertIn(phrase, self.js, phrase)


if __name__ == "__main__":
    unittest.main()
