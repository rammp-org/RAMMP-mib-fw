"""Offline checks for stationary pose capture."""
import json
import unittest
from unittest.mock import Mock

from seat_pose_record import ReadbackError, capture


def status():
    return {"state": "IDLE", "seat_elevation_outcome": "none", "axes": [{"cmd": {"vel": 0}}],
            "legs": [dict(name=name, node_id=node, channel=ch, online=True, moving=False,
                          pos=11875 if name == "RC" else 0, pos_age_ms=421)
                     for name, node, ch in [("MR", 3, 0), ("ML", 3, 1), ("RC", 1, 1),
                                            ("LCarr", 2, 0), ("RCarr", 2, 1)]],
            "imu": {"g": [-0.97, 9.63, -1.56], "gyro": [0, 0, 0], "cal": [0, 3, 1, 0]}}


def link_for(*states):
    link = Mock()
    replies = [(0x82, b'{"version": "2e9af68", "partition": "ota_0"}')]
    replies.extend((0x89, json.dumps(st).encode()) for st in states)
    link.request.side_effect = replies
    return link


class PoseTest(unittest.TestCase):
    def test_read_only_commands_and_complete_record(self):
        st = status()
        link = link_for(st, st)
        record = capture(link, "middle", samples=2, interval_s=0, reference="pivot", height_mm=150,
                         pitch_deg=0, roll_deg=0)
        self.assertEqual([(c.kwargs["mod"], c.args[0]) for c in link.request.call_args_list],
                         [(0x20, 2), (0x40, 9), (0x40, 9)])
        self.assertEqual(record["physical"]["floor_to_reference_mm"], 150)
        self.assertEqual(record["physical"]["pitch_nose_up_deg"], 0)
        for sample in record["samples"]:
            self.assertEqual(sample["status_reply"]["payload_utf8"], json.dumps(st))
            self.assertEqual(sample["axes"]["LCarr"]["pos_age_ms"], 421)
            self.assertEqual(sample["imu"]["g"], st["imu"]["g"])
            self.assertIsNone(sample["imu_sample_age_ms"])

    def test_absent_physical_measurements(self):
        record = capture(link_for(status()), "baseline", samples=1)
        self.assertTrue(all(v is None for v in record["physical"].values()))

    def test_bad_reference_or_measurement(self):
        for args in (dict(height_mm=130), dict(reference="axle", height_mm=-1),
                     dict(pitch_deg=float("nan"))):
            link = Mock()
            with self.assertRaises(ValueError):
                capture(link, "middle", **args)
            link.request.assert_not_called()

    def test_stale_motion_or_missing_values(self):
        for mutate in (lambda s: s["legs"][0].update(moving=True),
                       lambda s: s["legs"][3].update(pos_age_ms=2001),
                       lambda s: s["legs"][4].update(online=False),
                       lambda s: s.update(seat_elevation_outcome="moving"),
                       lambda s: s["imu"].update(gyro=[0.08, 0, 0]),
                       lambda s: s["imu"].update(age_ms=2010),
                       lambda s: s["imu"].pop("g"),
                       lambda s: s["axes"][0]["cmd"].update(vel=0.1),
                       lambda s: s["legs"].pop()):
            st = status()
            mutate(st)
            with self.assertRaises(ReadbackError):
                capture(link_for(st), "middle", samples=1)

    def test_mapping_must_match_throughout(self):
        changed = status()
        changed["legs"][2]["node_id"] = 10
        with self.assertRaisesRegex(ReadbackError, "mapping changed"):
            capture(link_for(status(), changed), "middle", samples=2, interval_s=0)


if __name__ == "__main__":
    unittest.main()
