"""규약 C-1.0 (docs/interfaces.md §4)과 서버 코드의 값이 같은지 확인한다.

문서나 코드 한쪽만 바꾸면 이 시험이 실패한다. 둘 다 바꾸려면 규약 변경 절차(§6)를 따른다.
"""
import inspect
import re
import unittest
from pathlib import Path

import relay
import robot_link
import stella_web

DOC = Path(__file__).resolve().parents[2] / "docs" / "interfaces.md"


def section_c() -> str:
    text = DOC.read_text(encoding="utf-8")
    start = text.index("## 4. 규약 C")
    return text[start:text.index("\n## 5.", start)]


def row(doc: str, field: str) -> str:
    """필드 표에서 `field` 줄의 값 칸."""
    m = re.search(rf"^\| `{re.escape(field)}` \| (.+) \|$", doc, re.M)
    assert m, f"문서에 {field} 줄이 없음"
    return m.group(1)


class ContractCTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.doc = section_c()
        cls.code = inspect.getsource(stella_web) + inspect.getsource(relay)

    def test_version(self):
        self.assertIn("C-1.0 확정", self.doc)

    def test_status_values(self):
        self.assertEqual(re.findall(r"`(\w+)`", row(self.doc, "auto.state").split("(")[0]),
                         list(relay.STATES))
        self.assertEqual(re.findall(r"`(\w+)`", row(self.doc, "auto.reason").split(",")[0]),
                         list(relay.REASONS))
        safety = re.findall(r"`(\w+)`", row(self.doc, "safety"))
        self.assertEqual(set(safety) - {"mode"}, set(relay.SAFETY_STARTABLE) | {"estop", "unknown"})

    def test_error_codes(self):
        documented = set(re.findall(r"^\| `(\d{3})` \| `(\w+)` \|", self.doc, re.M))
        used = {(str(c), r) for c, r in re.findall(r'error\((\d{3}), "(\w+)"\)', self.code)}
        used |= {("409", r) for r in re.findall(r'(?:return|else) "(\w+)"', inspect.getsource(relay.Relay.start_block))}
        used |= {("409", "stopped")}         # post_auto: 켜는 사이에 정지가 들어옴
        self.assertIn('or "stopped"', self.code)
        self.assertEqual(documented, used)

    def test_times(self):
        self.assertIn("**2초** 동안 요청이 없으면", self.doc)
        self.assertEqual(relay.Relay.__dataclass_fields__["browser_timeout_s"].default, 2.0)
        self.assertIn("1초 안에 답하지 않거나", self.doc)
        self.assertEqual(inspect.signature(stella_web.create_app).parameters["estop_timeout_s"].default, 1.0)
        self.assertIn("1초 동안 오지 않으면 `unknown`", self.doc)
        self.assertEqual(robot_link.RobotLink.__dataclass_fields__["stale_s"].default, 1.0)
        self.assertIn("0.5초 없으면 `null`", self.doc)
        self.assertEqual(relay.STATE_TIMEOUT, 0.5)

    def test_paths(self):
        documented = set(re.findall(r"^\| `(GET|POST) (/api/\w+)`", self.doc, re.M))
        routes = set(re.findall(r'add_(get|post)\("(/api/\w+)"', inspect.getsource(stella_web)))
        self.assertEqual(documented, {(m.upper(), p) for m, p in routes})


if __name__ == "__main__":
    unittest.main()
