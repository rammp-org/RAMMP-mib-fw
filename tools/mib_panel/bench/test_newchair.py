"""Offline protocol and move-guard regression tests."""
import json
from pathlib import Path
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


if __name__ == "__main__":
    unittest.main()
