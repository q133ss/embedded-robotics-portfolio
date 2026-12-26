"""Unit tests for the rclpy-free part of the bridge: freshness, extraction, status."""

from datetime import datetime, timedelta, timezone
import sys
from pathlib import Path
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from smart_anti_ice_bridge import telemetry as t  # noqa: E402

NOW = datetime(2026, 1, 31, 12, 0, tzinfo=timezone.utc)


def zone(state=2, command_on=True, wet=True, surface=-1.5, cable=0.5, current=0.42):
    return {"state": state, "command_on": command_on, "wet": wet,
            "surface_c": surface, "cable_c": cable, "current_a": current}


def payload(zones=None, received_at=None, **extra):
    data = {
        "version": 1, "uptime_ms": 1234, "air_c": -2.0, "humidity_pct": 91.5,
        "precipitation": False, "zones": zones or [zone(), zone(9)],
    }
    data.update(extra)
    return {"received_at": received_at or NOW.isoformat(), "sample": data}


class FreshnessTests(unittest.TestCase):
    def test_fresh_boundaries(self):
        self.assertTrue(t.is_fresh(NOW.isoformat(), NOW, 4.0))
        self.assertTrue(t.is_fresh((NOW - timedelta(seconds=4)).isoformat(), NOW, 4.0))
        self.assertFalse(t.is_fresh((NOW - timedelta(seconds=4.01)).isoformat(), NOW, 4.0))
        self.assertFalse(t.is_fresh((NOW + timedelta(seconds=1)).isoformat(), NOW, 4.0))

    def test_rejects_naive_or_garbage_timestamps(self):
        for value in ("2026-01-31T12:00:00", None, "yesterday", 42):
            with self.subTest(value):
                self.assertFalse(t.is_fresh(value, NOW, 4.0))


class ExtractTests(unittest.TestCase):
    def test_valid_payload(self):
        sample, received_at, fresh = t.extract(payload(), NOW, 4.0)
        self.assertIsNotNone(sample)
        self.assertEqual(received_at, NOW.isoformat())
        self.assertTrue(fresh)

    def test_stale_payload_keeps_sample(self):
        old = payload(received_at=(NOW - timedelta(seconds=10)).isoformat())
        sample, _, fresh = t.extract(old, NOW, 4.0)
        self.assertIsNotNone(sample)
        self.assertFalse(fresh)

    def test_unusable_payloads(self):
        for bad in (None, {}, {"sample": None}, {"received_at": NOW.isoformat()},
                    payload(zones=[zone()]), {"received_at": NOW.isoformat(), "sample": {"zones": "x"}},
                    payload(zones=[zone(), "not-a-dict"])):
            with self.subTest(bad=bad):
                sample, _, fresh = t.extract(bad, NOW, 4.0)
                self.assertIsNone(sample)
                self.assertFalse(fresh)


class ZoneStatusTests(unittest.TestCase):
    def test_heating_zone_is_ok(self):
        self.assertEqual(t.zone_status(payload()["sample"], 0, True), ("OK", "heating: heating command active"))

    def test_idle_zone_is_ok(self):
        sample = payload(zones=[zone(state=1, command_on=False), zone(9)])["sample"]
        self.assertEqual(t.zone_status(sample, 0, True), ("OK", "watching: heating command off"))

    def test_alarm_states_are_errors(self):
        for state, keyword in ((6, "sensor fault"), (7, "overheat"), (8, "blocked"), (10, "unexpected current")):
            sample = payload(zones=[zone(), zone(state=state)])["sample"]
            level, message = t.zone_status(sample, 1, True)
            self.assertEqual(level, "ERROR")
            self.assertIn(keyword, message)

    def test_blocked_gutter_mentions_pipe(self):
        sample = payload(zones=[zone(state=8, command_on=False), zone(9)])["sample"]
        level, message = t.zone_status(sample, 0, True)
        self.assertEqual(level, "ERROR")
        self.assertIn("blocked", message)

    def test_stale_or_missing_is_error(self):
        self.assertEqual(t.zone_status(payload()["sample"], 0, False), ("ERROR", "telemetry from the hub is stale"))
        self.assertEqual(t.zone_status(None, 0, True), ("ERROR", "no telemetry received from the hub"))

    def test_unknown_state_is_reported_not_crashed(self):
        sample = payload(zones=[zone(state=99, command_on=False), zone(9)])["sample"]
        self.assertEqual(t.zone_status(sample, 0, True), ("OK", "unknown_state_99: heating command off"))


class ZoneValuesTests(unittest.TestCase):
    def test_values_are_flat_strings(self):
        values = t.zone_values(payload()["sample"], 1)
        self.assertEqual(values["zone"], "drain pipe")
        self.assertEqual(values["state"], "drain_support")
        self.assertEqual(values["current_a"], "0.42")
        self.assertTrue(all(isinstance(value, str) for value in values.values()))


if __name__ == "__main__":
    unittest.main()
