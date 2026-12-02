#!/usr/bin/env python3
"""Offline RC recovery acceptance model. Run with python3 test_rc_recovery_model.py.

The fake drive clips targets to two independent limits. Its encoder follows an
accepted step instantly. This exercises command ordering only. PWM, current,
magnet motion, payload, time and real MCP266 enable behavior are not simulated.
"""
from dataclasses import dataclass, field
import unittest


NORMAL = (12000, 24500)
# Illustrative fixture inputs in counts, not commissioned hardware settings.
START = 11875
STEP = 20


class Refused(Exception):
    pass


@dataclass
class FakeDrive:
    position: int = START
    feedback_fresh: bool = True
    pid_limits: tuple = NORMAL
    software_limits: tuple = NORMAL
    enabled: bool = False
    hold: int | None = None
    events: list = field(default_factory=list)

    def feedback(self):
        if not self.feedback_fresh:
            raise Refused("missing fresh feedback")
        return self.position

    def write_limits(self, limits):
        if self.enabled:
            raise Refused("limit update with output enabled")
        self.pid_limits = limits
        self.software_limits = limits
        self.events.append(("limits", limits))

    def verify_limits(self, limits):
        if self.pid_limits != limits or self.software_limits != limits:
            raise Refused("controller limit readback mismatch")

    def effective(self, target):
        low = max(self.pid_limits[0], self.software_limits[0])
        high = min(self.pid_limits[1], self.software_limits[1])
        return min(high, max(low, target))

    def enable(self):
        self.enabled = True
        self.events.append(("enable", self.hold))

    def step(self, target):
        if not self.enabled:
            raise Refused("output disabled")
        self.position = self.effective(target)
        self.events.append(("step", target))

    def disable(self):
        self.enabled = False
        self.events.append(("disable",))


def restore(drive):
    """Restart cleanup uses the normal interval, even if host step state was lost."""
    drive.disable()
    if drive.enabled:
        raise Refused("release unconfirmed")
    drive.write_limits(NORMAL)
    drive.verify_limits(NORMAL)


def plan(drive, step, max_step):
    if drive.enabled:
        raise Refused("drive already enabled")
    drive.verify_limits(NORMAL)
    start = drive.feedback()
    if not START <= start < NORMAL[0] or not 0 < step <= max_step:
        raise Refused("expected below-limit start and bounded positive step")
    return start, min(start + step, NORMAL[0])


def prepare(drive, start, target):
    interval = (start, target)
    drive.write_limits(interval)
    drive.verify_limits(interval)
    drive.hold = start


def enable_at_hold(drive, start, target):
    drive.verify_limits((start, target))
    if drive.enabled or drive.feedback() != start or drive.effective(drive.hold) != start:
        raise Refused("enable would introduce a position error")
    drive.enable()


def recover(drive, step=STEP, max_step=STEP):
    start, target = plan(drive, step, max_step)
    try:
        prepare(drive, start, target)
        enable_at_hold(drive, start, target)
        drive.step(target)
        if drive.feedback() != target:
            raise Refused("step feedback mismatch")
        return start, target
    finally:
        restore(drive)


class RecoveryTest(unittest.TestCase):
    def assert_restored(self, drive):
        self.assertFalse(drive.enabled)
        drive.verify_limits(NORMAL)

    def test_positive_step_and_release(self):
        drive = FakeDrive()
        self.assertEqual(recover(drive), (11875, 11895))
        self.assertEqual(drive.events, [
            ("limits", (11875, 11895)), ("enable", 11875), ("step", 11895),
            ("disable",), ("limits", NORMAL),
        ])
        self.assert_restored(drive)

    def test_stop_at_normal_minimum(self):
        drive = FakeDrive(position=11995)
        self.assertEqual(recover(drive), (11995, 12000))
        self.assert_restored(drive)

    def test_invalid_requests_never_enable(self):
        for drive, step in [(FakeDrive(), -1), (FakeDrive(), 0), (FakeDrive(), STEP + 1),
                            (FakeDrive(position=12000), STEP), (FakeDrive(position=START - 1), STEP),
                            (FakeDrive(feedback_fresh=False), STEP),
                            (FakeDrive(software_limits=(12001, 24500)), STEP)]:
            with self.subTest(step=step, drive=drive), self.assertRaises(Refused):
                recover(drive, step)
            self.assertEqual(drive.events, [])

    def test_feedback_changed_after_hold_was_prepared(self):
        drive = FakeDrive()
        start, target = plan(drive, STEP, STEP)
        prepare(drive, start, target)
        drive.position -= 1
        with self.assertRaisesRegex(Refused, "position error"):
            enable_at_hold(drive, start, target)
        self.assertFalse(drive.enabled)
        restore(drive)

    def test_partial_temporary_limit_write(self):
        class PartialWrite(FakeDrive):
            def write_limits(self, limits):
                super().write_limits(limits)
                if limits != NORMAL:
                    self.software_limits = NORMAL

        drive = PartialWrite()
        with self.assertRaisesRegex(Refused, "readback"):
            recover(drive)
        self.assertFalse(any(event[0] == "enable" for event in drive.events))
        self.assert_restored(drive)

    def test_lost_feedback_during_step(self):
        class FeedbackLoss(FakeDrive):
            def step(self, target):
                super().step(target)
                self.feedback_fresh = False

        drive = FeedbackLoss()
        with self.assertRaisesRegex(Refused, "fresh feedback"):
            recover(drive)
        self.assert_restored(drive)

    def test_release_failure_prevents_limit_writes(self):
        class FailedRelease(FakeDrive):
            def disable(self):
                self.events.append(("failed disable",))

        drive = FailedRelease()
        with self.assertRaisesRegex(Refused, "release unconfirmed"):
            recover(drive)
        self.assertEqual(drive.events[-1], ("failed disable",))
        self.assertTrue(drive.enabled)

    def test_restart_with_controller_still_powered(self):
        for stage in ("prepared", "enabled", "stepped"):
            with self.subTest(stage=stage):
                drive = FakeDrive()
                start, target = plan(drive, STEP, STEP)
                prepare(drive, start, target)
                if stage in ("enabled", "stepped"):
                    enable_at_hold(drive, start, target)
                if stage == "stepped":
                    drive.step(target)
                # A fresh host has no record of the previous command.
                restore(drive)
                self.assertEqual(drive.events[-2:], [("disable",), ("limits", NORMAL)])
                self.assert_restored(drive)


if __name__ == "__main__":
    unittest.main(verbosity=2)
