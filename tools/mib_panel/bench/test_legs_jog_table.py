"""Offline tests for moving along the surveyed level table with firmware group moves."""
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parent / "legs_jog"))
import legs_jog as panel

ROWS = [{"label": f"Auto {ml}", "accel": [0, 9.8, 0], "counts": {"ML": ml, "MR": 3000 - ml, "RC": ml // 2}}
        for ml in (1000, 1600, 2200)]
LEG = {"min": 0, "max": 5000, "ready": True}


class MoveAlongTable(unittest.TestCase):
    def run_move(self, target_ml, captures):
        sent = []

        def group_move(target, run_dir, on_status):
            sent.append(dict(target))
            return {"outcome": "arrived"}

        with patch.object(panel, "survey", {"rows": ROWS}), \
                patch.object(panel, "capture", side_effect=[{"counts": c} for c in captures]), \
                patch.object(panel, "check_idle", return_value={}), \
                patch.object(panel, "support", return_value=(0, LEG)), \
                patch.object(panel.N, "group_move", side_effect=group_move), patch("builtins.print"):
            panel.move_along_table(target_ml)
        return sent

    def test_one_group_move_per_table_row(self):
        rows = [r["counts"] for r in ROWS]
        sent = self.run_move(2200, [rows[0], rows[1], rows[2]])
        self.assertEqual(sent, [rows[1], rows[2]])

    def test_a_short_group_is_corrected_with_another_group_move(self):
        rows = [r["counts"] for r in ROWS]
        short = {**rows[1], "RC": rows[1]["RC"] - 60}
        sent = self.run_move(1600, [rows[0], short, rows[1]])
        self.assertEqual(sent, [rows[1], rows[1]])

    def test_three_misses_stop_the_move(self):
        rows = [r["counts"] for r in ROWS]
        short = {**rows[1], "MR": rows[1]["MR"] + 150}
        with self.assertRaisesRegex(ValueError, "Height move stopped"):
            self.run_move(1600, [rows[0], short, short, short])

    def test_rows_from_fused_gravity_are_not_waypoints(self):
        rows = [{"label": "Center", "counts": {}}, ROWS[0]]
        with patch.object(panel, "survey", {"rows": rows}):
            self.assertEqual([r["label"] for r in panel.level_rows()], ["Auto 1000"])


if __name__ == "__main__":
    unittest.main()
