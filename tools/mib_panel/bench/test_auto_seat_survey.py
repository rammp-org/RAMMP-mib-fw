"""Offline tests for the automated sweep's panel client."""
import unittest
from unittest.mock import patch

import auto_seat_survey as sweep

IDLE = {"busy": None, "legs": {"MR": {"moving": False}}, "cool": {}}
DONE = {**IDLE, "last_jog": {"MR": {"requested": 200, "moved": 180}}}


class Move(unittest.TestCase):
    def panel(self, replies):
        panel = object.__new__(sweep.Panel)
        calls = []

        def request(path, body=None):
            calls.append(path)
            reply = replies[path].pop(0) if isinstance(replies[path], list) else replies[path]
            if isinstance(reply, Exception):
                raise reply
            return reply

        panel.request = request
        panel.state = lambda: DONE
        return panel, calls

    def test_busy_refusal_is_retried_without_estop(self):
        busy = sweep.Refused("Wait for the current operation")
        panel, calls = self.panel({"/api/move": [busy, busy, {"ok": True}]})
        with patch("time.sleep"):
            panel.move("MR", 200)
        self.assertEqual(calls, ["/api/move"] * 3)

    def test_other_refusal_stops_without_estop(self):
        panel, calls = self.panel({"/api/move": [sweep.Refused("MR is resting")]})
        with self.assertRaisesRegex(ValueError, "resting"):
            panel.move("MR", 200)
        self.assertNotIn("/api/estop", calls)

    def test_unanswered_move_sends_estop(self):
        panel, calls = self.panel({"/api/move": [TimeoutError("timed out")], "/api/estop": {"ok": True}})
        with self.assertRaises(OSError), patch("builtins.print"):
            panel.move("MR", 200)
        self.assertEqual(calls, ["/api/move", "/api/estop"])

    def test_stalled_short_jog_is_reported_not_fatal(self):
        panel, calls = self.panel({"/api/move": {"ok": True}})
        panel.state = lambda: {**IDLE, "last_jog": {"MR": {"requested": 93, "moved": 5}}}
        with patch("builtins.print") as printed:
            panel.move("MR", 93)
        self.assertNotIn("/api/estop", calls)
        self.assertIn("moved only +5", printed.call_args.args[0])

    def test_reversal_stops_the_sweep(self):
        panel, calls = self.panel({"/api/move": {"ok": True}, "/api/estop": {"ok": True}})
        panel.state = lambda: {**IDLE, "last_jog": {"MR": {"requested": 93, "moved": -30}}}
        with self.assertRaisesRegex(ValueError, "moved -30"), patch("builtins.print"):
            panel.move("MR", 93)

    def test_bad_finish_prints_reason_then_estops(self):
        panel, calls = self.panel({"/api/move": {"ok": True}, "/api/estop": {"ok": True}})
        with self.assertRaisesRegex(ValueError, "finish cleanly"), patch("builtins.print") as printed:
            panel.move("MR", -200)
        self.assertEqual(calls, ["/api/move", "/api/estop"])
        self.assertIn("Survey stopping after MR -200", printed.call_args_list[0].args[0])


if __name__ == "__main__":
    unittest.main()
