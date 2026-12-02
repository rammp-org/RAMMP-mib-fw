import csv
import json
from pathlib import Path
import tempfile
import unittest

from import_seat_survey import import_row


DATA = Path(__file__).resolve().parents[3] / "docs/new-chair-bringup/data"


class SurveyImportTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        self.table = root / "survey.csv"
        with (DATA / "ml-level-sweep.csv").open() as source, self.table.open("w", newline="") as out:
            reader = csv.DictReader(source)
            writer = csv.DictWriter(out, reader.fieldnames)
            writer.writeheader()
            for row in reader:
                writer.writerow({"point": row["point"], "ml_target_counts": row["ml_target_counts"],
                                 "result": "partial" if row["point"] == "20" else "pending"})
        self.original = self.table.read_bytes()
        self.reference = root / "reference.json"
        self.capture = root / "candidate.json"
        self.record = json.loads((DATA / "seat-pose-9m8vaf9f.json").read_text())
        self.record["physical"].update(roll_left_up_deg=0, reference="chassis rail")
        self.reference.write_text(json.dumps(self.record))
        self.record["physical"].update(roll_left_up_deg=None, pitch_nose_up_deg=None)
        for s in self.record["samples"]:
            s["axes"]["ML"]["pos"] = 59483
            status = json.loads(s["status_reply"]["payload_utf8"])
            next(leg for leg in status["legs"] if leg["name"] == "ML")["pos"] = 59483
            s["status_reply"]["payload_utf8"] = json.dumps(status)

    def submit(self, point=21):
        self.capture.write_text(json.dumps(self.record))
        import_row(self.table, point, self.reference, self.capture)
        with self.table.open() as stream:
            return list(csv.DictReader(stream))[point - 1]

    def test_estimate_and_explicit_overwrite(self):
        row = self.submit()
        self.assertEqual(row["result"], "IMU level estimate")
        self.assertEqual(row["measured_height_mm"], "")
        self.assertEqual(row["interpolated_height_mm"], "")
        with self.assertRaisesRegex(ValueError, "populated"):
            self.submit()
        self.record["physical"].update(pitch_nose_up_deg=0.04, roll_left_up_deg=-0.06)
        self.capture.write_text(json.dumps(self.record))
        import_row(self.table, 21, self.reference, self.capture, replace=True)
        self.assertIn("physical level verified", self.table.read_text())

    def test_partial_and_wrong_target(self):
        with self.assertRaisesRegex(ValueError, "populated"):
            self.submit(20)
        with self.assertRaisesRegex(ValueError, "median ML"):
            self.submit(22)
        self.assertEqual(self.table.read_bytes(), self.original)

    def test_incomplete_capture_or_external_measurement(self):
        self.record["physical"]["pitch_nose_up_deg"] = 0
        self.assertEqual(self.submit()["result"], "IMU level estimate")
        self.record["samples"].pop()
        with self.assertRaisesRegex(ValueError, "three samples"):
            self.submit()

    def test_tilt_limit(self):
        for sample in self.record["samples"]:
            raw = json.loads(sample["status_reply"]["payload_utf8"])
            sample["imu"]["g"][0] = raw["imu"]["g"][0] = -0.5
            sample["status_reply"]["payload_utf8"] = json.dumps(raw)
        with self.assertRaisesRegex(ValueError, "tilt outside"):
            self.submit()
        self.assertEqual(self.table.read_bytes(), self.original)

    def test_wrong_channel_and_conflicting_external_level(self):
        self.record["physical"]["roll_left_up_deg"] = -1.5
        with self.assertRaisesRegex(ValueError, "independent measurement"):
            self.submit()
        sample = self.record["samples"][-1]
        raw = json.loads(sample["status_reply"]["payload_utf8"])
        next(leg for leg in raw["legs"] if leg["name"] == "RC")["channel"] = 0
        sample["status_reply"]["payload_utf8"] = json.dumps(raw)
        with self.assertRaisesRegex(ValueError, "invalid RC"):
            self.submit()
        self.assertEqual(self.table.read_bytes(), self.original)


if __name__ == "__main__":
    unittest.main()
