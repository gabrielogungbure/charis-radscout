"""Foundation gate: repository hygiene and documentation integrity, not ROS tests."""
from pathlib import Path
import re
import unittest
import xml.etree.ElementTree as ET
from urllib.parse import unquote, urlsplit

ROOT = Path(__file__).resolve().parents[1]
REQUIRED = (
    "README.md",
    "LICENSE",
    "CONTRIBUTING.md",
    "CHANGELOG.md",
    "docs/PROJECT_CHARTER.md",
    "docs/ARCHITECTURE.md",
    "docs/DEVELOPMENT_ENVIRONMENT.md",
    "docs/ROADMAP.md",
    "docs/VERIFICATION.md",
    "docs/decisions/0001-simulation-platform.md",
    "src/README.md",
    ".github/workflows/foundation.yml",
)
# Standard inline Markdown links; ignore fenced code, external URLs and anchors.
LINK = re.compile(r"\]\(([^)\s]+)\)")


class FoundationTests(unittest.TestCase):
    def test_required_project_files(self):
        for name in REQUIRED:
            with self.subTest(path=name):
                path = ROOT / name
                self.assertTrue(path.is_file(), f"Missing {name}")
                self.assertTrue(path.read_text(encoding="utf-8").strip())

    def test_ros_package_versions_are_three_component(self):
        manifests = sorted((ROOT / "src").rglob("package.xml"))
        self.assertTrue(manifests, "No ROS package manifests found")
        for manifest in manifests:
            with self.subTest(package=str(manifest.relative_to(ROOT))):
                versions = ET.parse(manifest).getroot().findall("version")
                self.assertEqual(len(versions), 1)
                self.assertRegex(versions[0].text or "", r"\A[0-9]+\.[0-9]+\.[0-9]+\Z",
                                 "ROS package.xml version must be MAJOR.MINOR.PATCH")

    def test_mit_license_retained(self):
        content = (ROOT / "LICENSE").read_text(encoding="utf-8")
        self.assertIn("MIT License", content)
        self.assertIn("Copyright (c) 2026 Gabriel Ogungbure", content)
        self.assertIn('THE SOFTWARE IS PROVIDED "AS IS"', content)

    def test_internal_documentation_links_exist(self):
        docs = [ROOT / name for name in REQUIRED if name.endswith(".md")]
        for path in docs:
            fenced = False
            for line in path.read_text(encoding="utf-8").splitlines():
                if line.strip().startswith(("```", "~~~")):
                    fenced = not fenced
                    continue
                if fenced:
                    continue
                for link in LINK.findall(line):
                    parsed = urlsplit(link)
                    if parsed.scheme or parsed.netloc or not parsed.path:
                        continue
                    target = (path.parent / unquote(parsed.path)).resolve()
                    with self.subTest(document=str(path.relative_to(ROOT)), link=link):
                        self.assertTrue(target.is_relative_to(ROOT), "Link leaves repository")
                        self.assertTrue(target.exists(), f"Missing {target.relative_to(ROOT)}")

    def test_simulation_scope_explicit(self):
        scope = (ROOT / "docs/PROJECT_CHARTER.md").read_text(encoding="utf-8").lower()
        self.assertIn("non-goals", scope)
        self.assertIn("calibrated radiation measurements", scope)
        self.assertIn("physical robot drivers", scope)
        readme = (ROOT / "README.md").read_text(encoding="utf-8").lower()
        self.assertIn("simulation-only", readme)
        self.assertIn("archive/v0.1-prototype", readme)


if __name__ == "__main__":
    unittest.main()
