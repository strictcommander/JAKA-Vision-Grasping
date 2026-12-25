"""离线验证偏移参数，所有落盘操作只用测试临时目录。"""

from dataclasses import FrozenInstanceError
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import patch

from pick_offsets import DEFAULTS, FILENAME, MAX_DOWN, MAX_RIGHT, Offset, load_offsets, save_offsets


class OffsetTests(TestCase):
    def setUp(self):
        self.root = Path(self.enterContext(TemporaryDirectory()))
        self.file = self.root / FILENAME

    def test_defaults_by_original_cell(self):
        values = load_offsets(self.root)
        self.assertFalse(self.file.exists())
        for cell in range(1, 10):
            self.assertEqual(values["baseball"].right(cell), 20. if cell in (3,6,9) else 10.)
            for key in ("tennis", "pingpong"):
                self.assertEqual(values[key].right(cell), 5.)
        self.assertEqual({key: item.down_mm for key, item in values.items()},
                         {"baseball": 5., "tennis": 5., "pingpong": 0.})
        with self.assertRaises(TypeError):
            values["baseball"] = Offset((2.,)*9, 5.)

    def test_inputs_are_copied_and_frozen(self):
        cells = [0.]*9
        item = Offset(cells, -1.)
        cells[4] = 2.
        self.assertIsInstance(item.right_mm, tuple)
        self.assertEqual(item.right(5), 0.)
        with self.assertRaises(TypeError):
            item.right_mm[4] = 2.
        with self.assertRaises(FrozenInstanceError):
            item.down_mm = 3.

    def test_replace_and_reload(self):
        settings = {key: Offset(tuple((90*i + 10*cell - 143)/10 for cell in range(1,10)), i-1.)
                    for i,key in enumerate(DEFAULTS)}
        save_offsets(self.root, settings)
        data = load_offsets(self.root)
        self.assertEqual(data, settings)
        raw = json.loads(self.file.read_text(encoding="utf-8"))
        for key, item in settings.items():
            self.assertEqual(raw[key], {"right_mm": list(item.right_mm), "down_mm": item.down_mm})
            for cell, expected in enumerate(item.right_mm, 1):
                self.assertEqual(data[key].right(cell), expected)
        self.assertEqual(len({item.right(cell) for item in data.values() for cell in range(1,10)}), 27)
        save_offsets(self.root, DEFAULTS)
        self.assertEqual(load_offsets(self.root), DEFAULTS)
        self.assertEqual(list(self.root.iterdir()), [self.file])

    def test_write_failure_preserves_previous_settings(self):
        save_offsets(self.root, DEFAULTS)
        with patch.object(Path, "replace", side_effect=OSError), self.assertRaises(OSError):
            save_offsets(self.root, dict(DEFAULTS, tennis=Offset((0.,)*9, -1.)))
        self.assertEqual(load_offsets(self.root), DEFAULTS)
        self.assertEqual(list(self.root.iterdir()), [self.file])

    def test_edit_each_cell_does_not_change_any_other_cell(self):
        save_offsets(self.root, DEFAULTS)
        for name in DEFAULTS:
            for cell in range(1, 10):
                with self.subTest(name=name, cell=cell):
                    changed = dict(DEFAULTS)
                    cells = list(changed[name].right_mm)
                    cells[cell-1] = -12.3
                    changed[name] = Offset(cells, changed[name].down_mm)
                    save_offsets(self.root, changed)
                    restored = load_offsets(self.root)
                    for key, item in restored.items():
                        self.assertEqual(item.down_mm, DEFAULTS[key].down_mm)
                        for n in range(1, 10):
                            expected = -12.3 if (key,n) == (name,cell) else DEFAULTS[key].right(n)
                            self.assertEqual(item.right(n), expected)

    def test_legacy_file_only_changes_on_explicit_save(self):
        records = {
            "baseball": dict(right_mm=-1.3, extra_mm=2., down_mm=0.),
            "tennis": dict(right_mm=30., extra_mm=-60., down_mm=-10.),
            "pingpong": dict(right_mm=.1, extra_mm=.2, down_mm=10.),
        }
        original = json.dumps(records).encode("utf-8")
        self.file.write_bytes(original)
        with patch("pick_offsets.NamedTemporaryFile", side_effect=AssertionError("读取不可触发保存")):
            values = load_offsets(self.root)
        self.assertEqual(self.file.read_bytes(), original)
        self.assertEqual(values["baseball"], Offset((-1.3,-1.3,.7)*3, 0.))
        self.assertEqual(values["tennis"], Offset((30.,30.,-30.)*3, -10.))
        self.assertEqual(values["pingpong"], Offset((.1,.1,.3)*3, 10.))
        save_offsets(self.root, values)
        converted = json.loads(self.file.read_text(encoding="utf-8"))
        for key, item in values.items():
            self.assertEqual(converted[key], {"right_mm": list(item.right_mm), "down_mm": item.down_mm})
        self.assertEqual(load_offsets(self.root), values)

    def test_invalid_legacy_or_new_rows_are_not_repaired(self):
        row = dict(right_mm=10., extra_mm=5., down_mm=0.)
        for invalid in (dict(row, extra_mm=True), dict(row, right_mm=False), dict(row, down_mm=True),
                        dict(row, extra_mm=.05), dict(row, right_mm=.05), dict(row, extra_mm=20.1),
                        dict(row, right_mm=30.1, extra_mm=-10.), dict(row, extra_mm=float("inf")),
                        dict(row, right_mm=[0.]*9), dict(right_mm=3., down_mm=0.),
                        dict(right_mm=[0.]*8, down_mm=0.), dict(right_mm=[0.]*9, down_mm=0., z=1.)):
            with self.subTest(invalid=invalid):
                data = dict.fromkeys(DEFAULTS, row)
                data["tennis"] = invalid
                raw = json.dumps(data)
                self.file.write_text(raw, encoding="utf-8")
                with self.assertRaisesRegex(ValueError, FILENAME):
                    load_offsets(self.root)
                self.assertEqual(self.file.read_text(encoding="utf-8"), raw)

    def test_incomplete_save_does_not_replace_previous_values(self):
        save_offsets(self.root, DEFAULTS)
        for invalid in ({"tennis": DEFAULTS["tennis"]}, dict(DEFAULTS, unknown=DEFAULTS["baseball"]),
                        dict(DEFAULTS, baseball={}), None):
            with self.assertRaises(ValueError):
                save_offsets(self.root, invalid)
            self.assertEqual(load_offsets(self.root), DEFAULTS)

    def test_invalid_numbers_or_unknown_cells(self):
        for bound in (-1,1):
            Offset((bound*MAX_RIGHT,)*9, bound*MAX_DOWN)
        for values in (None, True, 5., "123456789", {}, (), (0.,)*8, (0.,)*10):
            with self.subTest(values=values), self.assertRaises(ValueError):
                Offset(values, 0.)
        bad = (float("nan"), float("inf"), float("-inf"), True, False, "1", None, .25, -.01)
        for value in (*bad, 10.1, -10.1):
            with self.subTest(down=value), self.assertRaises(ValueError):
                Offset((0.,)*9, value)
        for value in (*bad, 30.1, -30.1):
            for i in range(9):
                cells = [0.]*9
                cells[i] = value
                with self.subTest(right=value, cell=i+1), self.assertRaises(ValueError):
                    Offset(cells, 0.)
        for cell in (None, True, False, 0, 10, '6', 6., -1):
            with self.subTest(cell=cell), self.assertRaises(ValueError):
                DEFAULTS["baseball"].right(cell)

    def test_invalid_file_cannot_silently_switch_to_defaults(self):
        for data in ("{", "{}", "null", '{"baseball":{},"tennis":{},"pingpong":{}}'):
            self.file.write_text(data, encoding="utf-8")
            with self.subTest(data=data), self.assertRaisesRegex(ValueError,FILENAME):
                load_offsets(self.root)
