"""Offline protocol and move-guard regression tests."""
import json
from pathlib import Path
from itertools import count
from copy import deepcopy
import struct
import tempfile
import unittest
from unittest.mock import Mock, patch
import zlib

import mibnet
import newchair_both as both
import newchair_dump as dump
import newchair_leg as guard


class Chair:
    def __init__(self):
        self.legs = [
            dict(name=name, node_id=node, channel=channel, online=True,
                 pos=-1, pos_age_ms=10, min=-100, max=100, moving=True)
            for name, node, channel in (
                ("MR", 3, 0), ("ML", 3, 1), ("LCarr", 2, 0),
                ("RCarr", 2, 1), ("RC", 1, 1))
        ]
        self.commands = []
        self.reads = []
        self.failure = None
        self.s = Mock()

    def request(self, typ, payload=b"", **kwargs):
        if typ == 0x09:
            return 0x89, json.dumps({"legs": self.legs}).encode()
        if typ == 0x0A:
            self.commands.append(payload[0])
            return 0x81, bytes([typ, payload[0]])
        assert typ == 0x0E
        node, index, sub, nb = struct.unpack("<BHBB", payload)
        self.reads.append((node, index, sub, nb))
        if self.failure and self.commands:
            if self.failure == "drop" and index == 0x2031:
                return None, None
            if self.failure == "wrong" and index == 0x2030:
                return 0x8E, payload[:3] + bytes([3 - sub]) + bytes(4)
        # MIB sign extends 8- and 16-bit reads in its i32 reply.
        return 0x8E, payload[:4] + b"\xff" * 4


class BenchTest(unittest.TestCase):
    def setUp(self):
        self.chair = Chair()
        self.patch("newchair_leg.L", self.chair)

    def patch(self, *args):
        p = patch(*args)
        self.addCleanup(p.stop)
        return p.start()

    def test_reads_all_motor_channels(self):
        for leg, row in enumerate(self.chair.legs):
            node, channel = row["node_id"], row["channel"]
            off, sub = channel * 0x800, channel + 1
            self.assertEqual(guard.read(leg), (-1, -1, -1, 65535))
            self.assertEqual(self.chair.reads[-4:], [
                (node, 0x6064 + off, 0, 4), (node, 0x2030, sub, 2),
                (node, 0x2031, sub, 2), (node, 0x6041 + off, 0, 2)])

    def test_dump_follows_metadata_only(self):
        self.chair.legs[-1]["node_id"] = 7
        result = dump.dump()
        self.assertEqual(set(result), {2, 3, 7})
        self.assertNotIn("M1", result[7])
        rc = result[7]["M2"]
        self.assertEqual(rc["leg"], "RC")
        self.assertEqual(rc["encoder_mode_205B"], 255)
        self.assertEqual(rc["swlimit_607D"], [-1, -1])
        self.assertEqual(rc["profile_vel_6081"], 0xffffffff)
        self.assertIn((7, 0x2040, 7, 4), self.chair.reads)
        self.assertIn((7, 0x2038, 4, 4), self.chair.reads)

    def test_mapping_and_freshness_preflight(self):
        for fields in ({"channel": None}, {"channel": 2}, {"node_id": 0},
                       {"node_id": 2}, {"pos_age_ms": 2001}, {"online": False}):
            with self.subTest(fields=fields), patch.dict(self.chair.legs[4], fields):
                with self.assertRaises(guard.ReadbackError):
                    guard.move(4, 10)
        del self.chair.legs[4]["node_id"]
        with self.assertRaisesRegex(guard.ReadbackError, "node_id"):
            dump.dump()
        self.assertEqual(self.chair.commands, [])
        self.assertEqual(self.chair.reads, [])

    def test_below_limit_rear_caster_refuses_before_command(self):
        self.chair.legs[4].update(min=12000, max=24500)
        with patch.object(guard, "read_address", return_value=(11874, 0, 0, 0x0840)):
            with self.assertRaisesRegex(guard.ReadbackError, "start count 11874"):
                guard.move(4, 12000, absolute=True)
        self.assertEqual(self.chair.commands, [])
        self.chair.s.sendall.assert_not_called()

    def test_move_stops_on_wrong_channel_or_dropout(self):
        self.patch("newchair_leg.time.sleep")
        for failure in ("wrong", "drop"):
            with self.subTest(failure=failure), tempfile.TemporaryDirectory() as tmp:
                self.chair.failure = failure
                self.chair.commands.clear()
                self.chair.s.reset_mock()
                with patch.object(guard, "OUT", tmp), self.assertRaises(guard.ReadbackError):
                    guard.move(4, 20)
                self.assertEqual(self.chair.commands, [4])
                self.chair.s.sendall.assert_called_once_with(mibnet.frame(0x40, 8, b"\x01"))
                trace = json.loads(next(Path(tmp).glob("*.json")).read_text())
                self.assertIn("invalid SDO", trace["guard"])

    def rc_status(self):
        for row in self.chair.legs:
            row.update(moving=False, ready=True, commissioned=True, last_move={"outcome": "none", "target": 0})
        return {"state": "IDLE", "estop": {"latched": False}, "legs": self.chair.legs,
                "imu": {"g": [-0.97, 9.63, -1.56], "gyro": [0, 0, 0], "cal": [0, 3, 1, 0]}}

    def rc_feedback(self, **result):
        initial = self.rc_status()
        final = deepcopy(initial)
        final["legs"][4]["last_move"] = {"outcome": "arrived", "target": 19, **result}
        snapshots = self.patch("newchair_leg.status")
        snapshots.side_effect = lambda: initial if snapshots.call_count <= 2 else final

    def test_rc_step_captures_supports_through_release(self):
        self.rc_feedback()
        self.patch("newchair_leg.read_address").return_value = (-1, 0, 0, 0x0840)
        request = self.patch("newchair_leg.req")
        request.return_value = "OK"
        clock = self.patch("newchair_leg.time")
        clock.monotonic.side_effect = count(0.0, 0.025)
        with tempfile.TemporaryDirectory() as directory:
            guard.rc_step(20, directory)
            record = json.loads(next(Path(directory).glob("*.json")).read_text())
        request.assert_called_once_with(0x0A, struct.pack("<BBi", 4, 0, 19))
        self.assertGreaterEqual(record["trace"][-1][0] - record["release_first_seen_s"], 0.999)
        for sample in record["support_trace"]:
            self.assertEqual(set(sample["supports"]), {"ML", "MR", "RC"})
            self.assertEqual(sample["supports"]["RC"]["pos_age_ms"], 10)
            self.assertEqual(sample["imu"]["g"], [-0.97, 9.63, -1.56])
        self.assertIsNone(record["guard"])
        self.chair.s.sendall.assert_not_called()

    def test_reverse_step_uses_absolute_target_and_verifies_release(self):
        self.rc_feedback(target=-81)
        read = self.patch("newchair_leg.read_address")
        read.side_effect = lambda *args: (69 if read.call_count == 1 else -81, 0, 0, 0x0840)
        request = self.patch("newchair_leg.req")
        request.return_value = "OK"
        self.patch("newchair_leg.time").monotonic.side_effect = count(0.0, 0.025)
        with tempfile.TemporaryDirectory() as directory:
            guard.rc_step(-150, directory)
            record = json.loads(next(Path(directory).glob("*.json")).read_text())
        request.assert_called_once_with(0x0A, struct.pack("<BBi", 4, 0, -81))
        self.assertEqual(record["counts"], -150)
        self.assertEqual(record["trace"][-1][1], -81)
        self.assertGreaterEqual(record["trace"][-1][0] - record["release_first_seen_s"], 0.999)
        self.chair.s.sendall.assert_not_called()

    def test_signed_rc_preflight(self):
        self.rc_feedback()
        read = self.patch("newchair_leg.read_address")
        request = self.patch("newchair_leg.req")
        for start, increment, error, reason in (
                (0, -151, ValueError, "magnitude"), (0, 151, ValueError, "magnitude"),
                (0, 0, ValueError, "magnitude"),
                (-100, -1, guard.ReadbackError, "target outside installed limits"),
                (100, 1, guard.ReadbackError, "target outside installed limits"),
                (-101, 1, guard.ReadbackError, "start count"),
                (101, -1, guard.ReadbackError, "start count")):
            with self.subTest(start=start, increment=increment), tempfile.TemporaryDirectory() as directory:
                read.return_value = (start, 0, 0, 0x40)
                with self.assertRaisesRegex(error, reason):
                    guard.rc_step(increment, directory)
        request.assert_not_called()
        self.chair.s.sendall.assert_not_called()

    def test_reverse_step_guards_both_encoder_edges_and_signed_current(self):
        self.rc_feedback(target=-20)
        self.patch("newchair_leg.req").return_value = "OK"
        for pos, current, guard_reason in ((81, 0, "outside step"), (-101, 0, "outside step"),
                                           (-15, -2501, "current")):
            with self.subTest(pos=pos, current=current), tempfile.TemporaryDirectory() as directory:
                samples = [(0, 0, 0, 0x40), (pos, 0, current, 0x27), (pos, 0, 0, 0x40)]
                self.chair.s.sendall.reset_mock()
                with patch.object(guard, "read_address", side_effect=samples):
                    with self.assertRaisesRegex(guard.ReadbackError, guard_reason):
                        guard.rc_step(-20, directory)
                self.chair.s.sendall.assert_called_once_with(mibnet.frame(0x40, 8, b"\x01"))

    def test_support_sample_checks_accelerometer_only_when_reported(self):
        st = self.rc_status()
        self.assertNotIn("a", guard.support_sample(st, 0)["imu"])
        st["imu"]["a"] = [-0.8, 9.7, -1.3]
        self.assertEqual(guard.support_sample(st, 0)["imu"]["a"], [-0.8, 9.7, -1.3])
        st["imu"]["a"] = [-0.8, float("nan"), -1.3]
        with self.assertRaisesRegex(guard.ReadbackError, "IMU a"):
            guard.support_sample(st, 0)

    def test_rc_step_refuses_missing_imu_or_wrong_motor_before_command(self):
        st = self.rc_status()
        self.patch("newchair_leg.status").return_value = st
        self.patch("newchair_leg.read_address").return_value = (-1, 0, 0, 0x0840)
        del st["imu"]["g"]
        with tempfile.TemporaryDirectory() as directory:
            with self.assertRaisesRegex(guard.ReadbackError, "IMU"):
                guard.rc_step(20, directory)
            self.chair.legs[-1]["node_id"] = 10
            with self.assertRaisesRegex(guard.ReadbackError, "node 1"):
                guard.rc_step(20, directory)
        self.assertEqual(self.chair.commands, [])

    def test_rc_releases_between_motor_sample_and_arrival_reply(self):
        initial = self.rc_status()
        moving = deepcopy(initial)
        moving["legs"][4].update(moving=True, last_move={"outcome": "moving", "target": 19})
        finished = deepcopy(initial)
        finished["legs"][4]["last_move"] = {"outcome": "arrived", "target": 19}
        # The first terminal STATUS reply arrives just after the last energized SDO sample.
        snapshots = self.patch("newchair_leg.status")
        snapshots.side_effect = lambda: (initial if snapshots.call_count <= 2 else
                                        moving if snapshots.call_count <= 5 else finished)
        read = self.patch("newchair_leg.read_address")
        read.side_effect = lambda *args: ((19, 10, 15, 0x27) if 2 <= snapshots.call_count <= 5
                                          and read.call_count > 1 else
                                          (-1 if read.call_count == 1 else 19, 0, 0, 0x0840))
        self.patch("newchair_leg.req").return_value = "OK"
        self.patch("newchair_leg.time").monotonic.side_effect = count(0.0, 0.025)
        with tempfile.TemporaryDirectory() as directory:
            guard.rc_step(20, directory)
            record = json.loads(next(Path(directory).glob("*.json")).read_text())
        drive = [row for row in record["trace"] if row[2] != 0]
        self.assertLess(drive[-1][0], record["release_first_seen_s"])
        self.assertGreaterEqual(record["trace"][-1][0] - record["release_first_seen_s"], 0.999)
        self.chair.s.sendall.assert_not_called()

    def test_rc_step_latches_stop_on_energized_release(self):
        self.rc_feedback()
        read = self.patch("newchair_leg.read_address")
        read.side_effect = lambda *args: (-1, 0, 0, 0x0840 if read.call_count == 1 else 0x27)
        self.patch("newchair_leg.req").return_value = "OK"
        self.patch("newchair_leg.time").monotonic.side_effect = count(0.0, 0.025)
        with tempfile.TemporaryDirectory() as directory:
            with self.assertRaisesRegex(guard.ReadbackError, "still energized"):
                guard.rc_step(20, directory)
            record = json.loads(next(Path(directory).glob("*.json")).read_text())
        self.assertEqual(record["after_guard"][3], 0x27)
        self.chair.s.sendall.assert_called_once_with(mibnet.frame(0x40, 8, b"\x01"))

    def test_survey_accepts_a_small_rc_miss_only_after_release(self):
        self.rc_feedback(
            outcome="FAILED", final=-8,
            reason="not within 25 counts 2.0 s after the profile ended (median -8)")
        read = self.patch("newchair_leg.read_address")
        read.side_effect = lambda *args: (-80, 0, 0, 0x40) if read.call_count == 1 else (-8, 0, 20, 0x40)
        self.patch("newchair_leg.req").return_value = "OK"
        self.patch("newchair_leg.time").monotonic.side_effect = count(0.0, 0.025)
        with tempfile.TemporaryDirectory() as directory:
            result = guard.rc_step(99, directory, release_current_limit=30, arrival_tolerance=40)
        self.assertEqual(result["outcome"], "FAILED")
        self.assertTrue(result["within_survey_tolerance"])
        self.chair.s.sendall.assert_not_called()

    def short_step(self, final, held, tolerance=25):
        self.rc_feedback(
            outcome="FAILED", final=final,
            reason=f"not within 25 counts 2.0 s after the profile ended (median {final})")
        read = self.patch("newchair_leg.read_address")
        read.side_effect = lambda *args: (-80, 0, 0, 0x40) if read.call_count == 1 else (held, 0, 20, 0x40)
        self.patch("newchair_leg.req").return_value = "OK"
        self.patch("newchair_leg.time").monotonic.side_effect = count(0.0, 0.025)
        with tempfile.TemporaryDirectory() as directory:
            return guard.rc_step(99, directory, release_current_limit=30, arrival_tolerance=tolerance)

    def test_released_undershoot_is_reported_without_estop(self):
        result = self.short_step(-30, -30)
        self.assertEqual(result["outcome"], "FAILED")
        self.assertTrue(result["stopped_short"])
        self.chair.s.sendall.assert_not_called()

    def test_release_check_shortfall_is_reported_without_estop(self):
        self.rc_feedback(outcome="FAILED", final=-30,
                         reason="released position outside target tolerance")
        read = self.patch("newchair_leg.read_address")
        read.side_effect = lambda *args: (-80, 0, 0, 0x40) if read.call_count == 1 else (-30, 0, 20, 0x40)
        self.patch("newchair_leg.req").return_value = "OK"
        self.patch("newchair_leg.time").monotonic.side_effect = count(0.0, 0.025)
        with tempfile.TemporaryDirectory() as directory:
            result = guard.rc_step(99, directory, release_current_limit=30, arrival_tolerance=25)
        self.assertTrue(result["stopped_short"])
        self.chair.s.sendall.assert_not_called()

    def test_overshoot_or_drift_after_stopping_still_estops(self):
        with self.assertRaisesRegex(guard.ReadbackError, "FAILED"):
            self.short_step(22, 22, tolerance=0)  # past the 19 target: never "short"
        self.chair.s.sendall.assert_called_once_with(mibnet.frame(0x40, 8, b"\x01"))
        self.chair.s.sendall.reset_mock()
        with self.assertRaisesRegex(guard.ReadbackError, "after stopping short"):
            self.short_step(-30, 40)
        self.chair.s.sendall.assert_called_once_with(mibnet.frame(0x40, 8, b"\x01"))

    def test_post_stop_observation_keeps_trip_and_measures_zero_tail(self):
        self.rc_feedback()
        request = self.patch("newchair_leg.req")
        request.return_value = "OK"
        clock = self.patch("newchair_leg.time")
        clock.monotonic.side_effect = count(0.0, 0.025)
        read = self.patch("newchair_leg.read_address")
        residual = iter([25, 0, 32, 0, 20])

        def motor_sample(*args):
            if read.call_count == 1:
                return -1, 0, 0, 0x0840
            current = next(residual, 0) if self.chair.s.sendall.called else 27
            return 19, 0, current, 0x0440

        read.side_effect = motor_sample
        with tempfile.TemporaryDirectory() as directory:
            with self.assertRaisesRegex(guard.ReadbackError, "still energized"):
                guard.rc_step(20, directory)
            record = json.loads(next(Path(directory).glob("*.json")).read_text())
        observation = record["post_stop_observation"]
        samples = observation["samples"]
        self.assertGreaterEqual(samples[-1]["t"] - samples[0]["t"], 2.49)
        self.assertEqual([row["motor"][2] for row in samples[:6]], [25, 0, 32, 0, 20, 0])
        self.assertEqual(observation["zero_since_s"], samples[5]["t"])
        self.assertGreater(observation["zero_tail_s"], 0.5)
        self.assertTrue(all("imu" in sample["panel"] for sample in samples))
        self.assertTrue(all(set(sample["panel"]["supports"]) == {"ML", "MR", "RC"}
                            for sample in samples))
        self.chair.s.sendall.assert_called_once_with(mibnet.frame(0x40, 8, b"\x01"))
        request.assert_called_once_with(0x0A, struct.pack("<BBi", 4, 0, 19))

    def test_rc_refusal_preserves_reply_and_fails(self):
        self.rc_feedback()
        self.patch("newchair_leg.read_address").return_value = (-1, 0, 0, 0x0840)
        self.patch("newchair_leg.req").return_value = "ERROR: move refused"
        with tempfile.TemporaryDirectory() as directory:
            with self.assertRaises(guard.MoveRefused):
                guard.rc_step(20, directory)
            record = json.loads(next(Path(directory).glob("*.json")).read_text())
        self.assertIn("move refused", record["refusal"])
        self.chair.s.sendall.assert_not_called()

    def test_rc_aborts_on_overshoot(self):
        self.rc_feedback()
        read = self.patch("newchair_leg.read_address")
        read.side_effect = lambda *args: (-1 if read.call_count == 1 else 100, 0, 0, 0x0840)
        self.patch("newchair_leg.req").return_value = "OK"
        with tempfile.TemporaryDirectory() as directory:
            with self.assertRaisesRegex(guard.ReadbackError, "outside step"):
                guard.rc_step(20, directory)
            record = json.loads(next(Path(directory).glob("*.json")).read_text())
        self.assertEqual(record["step_margin_counts"], 80)
        self.chair.s.sendall.assert_called_once()

    def test_rc_rejects_wrong_terminal_target_controller_failure_and_stale_result(self):
        self.patch("newchair_leg.read_address").return_value = (-1, 0, 0, 0x0840)
        self.patch("newchair_leg.req").return_value = "OK"
        clock = self.patch("newchair_leg.time")
        for outcome, target, initial_outcome, reason in (
                ("arrived", 20, "none", "target differs"),
                ("FAILED", 19, "none", "FAILED"),
                ("arrived", 19, "arrived", "unchanged")):
            initial = self.rc_status()
            initial["legs"][4]["last_move"] = {"outcome": initial_outcome, "target": 19}
            final = deepcopy(initial)
            final["legs"][4]["last_move"] = {"outcome": outcome, "target": target}
            clock.monotonic.side_effect = count(0.0, 0.025)
            self.chair.s.sendall.reset_mock()
            with self.subTest(reason=reason), tempfile.TemporaryDirectory() as directory:
                with patch.object(guard, "status") as status:
                    status.side_effect = lambda: initial if status.call_count <= 2 else final
                    with self.assertRaisesRegex(guard.ReadbackError, reason):
                        guard.rc_step(20, directory)
                record = json.loads(next(Path(directory).glob("*.json")).read_text())
                self.assertIn(reason, record["guard"])
                self.chair.s.sendall.assert_called_once()

    def test_paired_move_stops_on_dropout(self):
        self.chair.failure = "drop"
        with self.assertRaises(guard.ReadbackError):
            both.chunk({0: 10, 1: -10})
        self.assertEqual(self.chair.commands, [0, 1])
        self.chair.s.sendall.assert_called_once_with(mibnet.frame(0x40, 8, b"\x01"))

    def test_paired_move_completes_on_both_mapped_channels(self):
        for row in self.chair.legs:
            row["moving"] = False
        self.chair.legs[0]["node_id"] = self.chair.legs[1]["node_id"] = 9
        # Tick the monitor clock while leaving SDO sampling on its real clock.
        clock = Mock()
        clock.monotonic.side_effect = [0, 0, 1]
        with patch.object(both, "time", clock):
            result, why = both.chunk({0: 10, 1: -10})
        self.assertIsNone(why)
        self.assertEqual(result["moved"], {0: 0, 1: 0})
        self.assertEqual(self.chair.commands, [0, 1])
        self.assertEqual({entry[0] for entry in self.chair.reads}, {9})
        self.chair.s.sendall.assert_not_called()

    def test_late_sample(self):
        with patch("newchair_leg.time.monotonic", side_effect=[0, 0, 0, 0, 0, 0.51]):
            with self.assertRaisesRegex(guard.ReadbackError, "stale"):
                guard.read_address(1, 1)

    def test_reply_frame_crc(self):
        link = mibnet.Link.__new__(mibnet.Link)
        link.s = Mock()
        packet = bytearray(mibnet.frame(0x40, 0x89, b"{}"))
        packet[2] = 0x11
        packet[-4:] = struct.pack("<I", zlib.crc32(packet[:-4]))
        link.buf = bytes(packet)
        self.assertEqual(next(link.frames()), (0x40, 0x89, b"{}"))
        packet[-1] ^= 1
        link.buf = bytes(packet)
        with self.assertRaisesRegex(ValueError, "CRC"):
            next(link.frames())


class GroupMove(unittest.TestCase):
    LEGS = [dict(name=n, node_id=node, channel=ch, online=True, pos=pos, pos_age_ms=10,
                 min=0, max=30000, moving=False)
            for n, node, ch, pos in (("MR", 3, 0, 20000), ("ML", 3, 1, 10000), ("RC", 1, 1, 15000))]

    def run_group(self, current=100, outcomes=("moving", "moving", "arrived")):
        replies = iter(outcomes)
        states = lambda: {"legs": self.LEGS, "estop": {"latched": False},
                          "seat_elevation_outcome": next(replies, "arrived")}
        with patch.object(guard, "status", side_effect=states), \
                patch.object(guard, "req", return_value="OK") as request, \
                patch.object(guard, "read_address", side_effect=lambda node, ch: (
                    {(3, 0): 20000, (3, 1): 10000, (1, 1): 15000}[(node, ch)], 0, current, 0x27)), \
                patch.object(guard, "estop") as stop, \
                patch.object(guard.time, "sleep"), patch("builtins.print"):
            try:
                return guard.group_move({"ML": 10100, "MR": 20050, "RC": 15020}), request, stop
            except guard.ReadbackError as error:
                return error, request, stop

    def test_sends_one_seat_counts_command_and_waits_for_arrival(self):
        result, request, stop = self.run_group()
        request.assert_called_once_with(0x10, struct.pack("<iii", 10100, 20050, 15020))
        self.assertEqual(result["outcome"], "arrived")
        stop.assert_not_called()

    def test_a_dropped_sdo_reply_does_not_stop_the_group(self):
        counts = {(3, 0): 20000, (3, 1): 10000, (1, 1): 15000}
        calls = []

        def read(node, ch):
            calls.append(1)
            if len(calls) == 2:
                raise guard.ReadbackError("missing or invalid SDO reply for node 1 0x2030:2")
            return counts[(node, ch)], 0, 100, 0x27

        replies = iter(("moving", "arrived"))
        with patch.object(guard, "status", side_effect=lambda: {
                    "legs": self.LEGS, "estop": {"latched": False},
                    "seat_elevation_outcome": next(replies, "arrived")}), \
                patch.object(guard, "req", return_value="OK"), \
                patch.object(guard, "read_address", side_effect=read), \
                patch.object(guard, "estop") as stop, \
                patch.object(guard.time, "sleep"), patch("builtins.print"):
            result = guard.group_move({"ML": 10100, "MR": 20050, "RC": 15020})
        self.assertEqual(result["outcome"], "arrived")
        stop.assert_not_called()

    def test_overcurrent_on_any_leg_estops(self):
        result, _, stop = self.run_group(current=2600)
        self.assertIn("current 26.0 A", str(result))
        stop.assert_called_once()


if __name__ == "__main__":
    unittest.main()
