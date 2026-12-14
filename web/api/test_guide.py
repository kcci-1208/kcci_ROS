"""web 4.6 시험: docs/web-guide.md(사용설명서)에 API·실행 옵션·화면 항목이 빠지지 않았는지 확인한다.

설명이 맞는지까지는 알 수 없다. 사용법이 바뀌면 사람이 내용을 함께 고친다.
실행 (저장소 루트에서): python -m unittest discover -s web/api -v
"""
from __future__ import annotations

import re
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
from robot_link import RobotLink  # noqa: E402
from stella_web import create_app  # noqa: E402


def read(path: str) -> str:
    return (ROOT / path).read_text(encoding="utf-8")


class GuideTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.guide = read("docs/web-guide.md")

    def test_api_paths(self):
        app = create_app(RobotLink(url="ws://127.0.0.1:1"), None)
        paths = {(r.method, r.resource.canonical) for r in app.router.routes()
                 if r.method in ("GET", "POST") and r.resource.canonical != "/ui"}
        self.assertIn(("GET", "/api/status"), paths)
        documented = set(re.findall(r"^\| `(GET|POST) (/\S*)`", self.guide, re.M))
        self.assertEqual(documented, paths)

    def test_options_and_defaults(self):
        source = read("web/api/stella_web.py")
        options = dict(re.findall(r'add_argument\("(--[\w-]+)"(?:.*?default="?([^",)]+))?', source))
        self.assertGreater(len(options), 5)
        documented = dict(re.findall(r"^\| `(--[\w-]+)` \| `?([^`|]+?)`? \|", self.guide, re.M))
        self.assertEqual(documented.keys(), options.keys())
        for name, default in options.items():
            if default:         # 켜고 끄는 옵션에는 기본값이 없다
                self.assertEqual(documented[name], default, name)

    def test_screen_labels(self):
        html, js = read("web/ui/index.html"), read("web/ui/app.js")
        labels = re.findall(r"<dt>(.*?)</dt>", html) + re.findall(r"<button[^>]*>(.*?)</button>", html)
        table = js[js.index("const FORMAT"):js.index("function text")]
        values = re.findall(r'[\w"]+: "([^"]+)"', table) + re.findall(r'\? "([^"]+)" : "([^"]+)"', table)
        words = {w for v in values for w in ([v] if isinstance(v, str) else v)}
        self.assertIn("앞에 장애물", words)
        self.assertIn("켜짐", words)
        missing = [w for w in {*labels, *words} if w not in self.guide]
        self.assertEqual(missing, [])


if __name__ == "__main__":
    unittest.main()
