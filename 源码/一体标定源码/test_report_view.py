"""仅用内存中的模拟结果和控件核对联合标定报告。"""
from pathlib import Path
import sys
import unittest
from unittest.mock import MagicMock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.extend(str(ROOT / part) for part in ("联合标定源码", "台面标定源码"))

import report_view as view


class ReportViewTest(unittest.TestCase):
    def render(self, *, peak=1., check=2., reference=1., confirmed=False):
        app = MagicMock()
        app.p.side_effect = lambda value: value
        s = app.session
        s.previous.read_text.return_value = '{"saved_at":"2026-01-01T00:00:00"}'
        s.plane.rms = .2
        s.table.return_value = [(0, 0), (-30, 30), (30, 30), (-30, -30), (30, -30)]
        s.result = dict(current_user_id=1, current_tool_id=2, z_span_mm=.4,
                        rms_mm=peak/2, max_mm=peak, check_mm=check,
                        errors_mm=[peak, 0., 0., 0., check],
                        matrix_mm=[[1, 0, 0], [0, 1, 0], [0, 0, 1]],
                        reference_positions_mm=[[0., 0., 0.]]*4 + [[30+check, -30., 0.]])
        if confirmed:
            s.result["error_confirmed"] = True
        review = dict(held_out_mm=[reference, .4, .3, .2, check], check_mm=check)
        with patch.object(view.tk, "Frame"), patch.object(view, "assess", return_value=review):
            view.render(app)
        return [(call.args[1].strip(), call.args[3]) for call in app.text.call_args_list]

    def test_confirmed_excess_highlights_fitting_and_check_errors(self):
        for peak, check in ((5.25, 1.), (2., 6.75), (5.25, 6.75)):
            with self.subTest(peak=peak, check=check):
                fields = self.render(peak=peak, check=check, confirmed=True)
                self.assertIn(("联合标定超限，已人工确认", view.AMBER), fields)
                self.assertFalse(any("通过" in t or "限值内" in t for t, _ in fields))
                for value in (peak, check):
                    if value > 5:
                        self.assertIn((f"{value:.3f} mm", view.AMBER), fields)
                        self.assertIn((f"{value:.3f}", view.AMBER), fields)
                if check > 5:
                    self.assertIn(("验证误差    6.750 mm", view.AMBER), fields)
                    self.assertEqual(fields.count(("6.750", view.AMBER)), 2)

    def test_reference_error_is_separate_from_official_acceptance(self):
        fields = self.render(peak=5., check=5., reference=6.)
        self.assertIn(("联合标定通过", view.GREEN), fields)
        self.assertIn(("6.000", view.AMBER), fields)
        self.assertNotIn(("5.000", view.AMBER), fields)
        self.assertTrue(any("独立验证" in text and "仅供参考" in text for text, _ in fields))
        self.assertFalse(any("人工确认" in text for text, _ in fields))

    def test_regular_result_is_green(self):
        fields = self.render()
        self.assertIn(("联合标定通过", view.GREEN), fields)
        self.assertIn(("验证误差    2.000 mm", view.GREEN), fields)
        self.assertFalse(any(ink == view.AMBER for _, ink in fields))


if __name__ == "__main__":
    unittest.main()
