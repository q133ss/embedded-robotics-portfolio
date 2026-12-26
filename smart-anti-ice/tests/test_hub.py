"""Host tests for hub.py: telemetry validation, SQLite retention and HTTP API."""

import csv
import io
import json
import sqlite3
import sys
import tempfile
import threading
import unittest
import urllib.request
from contextlib import closing
from datetime import datetime, timedelta, timezone
from functools import partial
from http.server import ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import hub  # noqa: E402


def sample(**overrides):
    zone = {"state": 2, "command_on": True, "wet": True,
            "surface_c": -1.5, "cable_c": 0.5, "current_a": 0.42}
    data = {
        "version": 1, "uptime_ms": 1234, "air_c": -2.0, "humidity_pct": 91.5,
        "precipitation": False,
        "zones": [dict(zone), dict(zone, state=9, current_a=None)],
    }
    data.update(overrides)
    return data


class ParseTelemetryTests(unittest.TestCase):
    def test_accepts_valid_line(self):
        raw = json.dumps(sample()).encode() + b"\n"
        self.assertEqual(hub.parse_telemetry(raw), sample())

    def test_current_a_is_optional(self):
        line = sample()
        for zone in line["zones"]:
            zone.pop("current_a")
        self.assertIsNotNone(hub.parse_telemetry(json.dumps(line).encode() + b"\n"))

    def test_rejects_malformed_lines(self):
        good = json.dumps(sample())
        cases = {
            "no newline": good.encode(),
            "oversized": (good + " " * 1100).encode() + b"\n",
            "not json": b"hello\n",
            "bool uptime": (good.replace('"uptime_ms": 1234', '"uptime_ms": true') + "\n").encode(),
            "bad version": (good.replace('"version": 1', '"version": 2') + "\n").encode(),
            "nan air": (good.replace('"air_c": -2.0', '"air_c": NaN') + "\n").encode(),
            "bool temperature": (good.replace('"surface_c": -1.5', '"surface_c": false') + "\n").encode(),
            "bad state": (good.replace('"state": 9', '"state": 11') + "\n").encode(),
            "bad current": (good.replace('"current_a": 0.42', '"current_a": "0.42"') + "\n").encode(),
            "precipitation is not bool": (
                good.replace('"precipitation": false', '"precipitation": 0') + "\n").encode(),
            "three zones": (good[:-1] + ", " + json.dumps(sample()["zones"][0]) + "]}\n").encode(),
        }
        for name, raw in cases.items():
            with self.subTest(name):
                self.assertIsNone(hub.parse_telemetry(raw))


class DatabaseTestCase(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.db_path = Path(self.tmp.name) / "telemetry.sqlite3"
        hub.initialize(self.db_path)

    def tearDown(self):
        self.tmp.cleanup()

    def insert(self, received_at, payload):
        with closing(sqlite3.connect(self.db_path)) as db, db:
            db.execute("INSERT INTO telemetry (received_at, payload) VALUES (?, ?)",
                       (received_at.isoformat(), json.dumps(payload)))

    def count(self):
        with closing(sqlite3.connect(self.db_path)) as db:
            return db.execute("SELECT COUNT(*) FROM telemetry").fetchone()[0]


class RetentionTests(DatabaseTestCase):
    def test_prune_removes_only_expired_rows(self):
        now = datetime(2026, 1, 31, 12, 0, tzinfo=timezone.utc)
        self.insert(now - timedelta(days=31), sample())
        self.insert(now - timedelta(days=29), sample())
        self.insert(now, sample())
        with closing(sqlite3.connect(self.db_path)) as db, db:
            self.assertEqual(hub.prune(db, 30, now=now), 1)
            self.assertEqual(hub.prune(db, 0, now=now), 0)
        self.assertEqual(self.count(), 2)

    def test_initialize_is_idempotent(self):
        hub.initialize(self.db_path)
        self.assertEqual(self.count(), 0)


class QuietDashboard(hub.Dashboard):
    def log_message(self, *args):
        pass


class DashboardTests(DatabaseTestCase):
    def setUp(self):
        super().setUp()
        self.server = ThreadingHTTPServer(
            ("127.0.0.1", 0), partial(QuietDashboard, db_path=self.db_path))
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.base = f"http://127.0.0.1:{self.server.server_port}"

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        super().tearDown()

    def get(self, path):
        with urllib.request.urlopen(self.base + path, timeout=5) as response:
            return response.headers, response.read()

    def test_latest_is_null_when_database_is_empty(self):
        headers, body = self.get("/api/latest")
        self.assertEqual(headers["Cache-Control"], "no-store")
        self.assertIsNone(json.loads(body))

    def test_latest_returns_newest_row(self):
        t0 = datetime(2026, 1, 31, 12, 0, tzinfo=timezone.utc)
        self.insert(t0, sample())
        self.insert(t0 + timedelta(seconds=1), sample(uptime_ms=2234))
        payload = json.loads(self.get("/api/latest")[1])
        self.assertEqual(payload["received_at"], (t0 + timedelta(seconds=1)).isoformat())
        self.assertEqual(payload["sample"]["uptime_ms"], 2234)

    def test_history_csv_is_chronological_with_current_column(self):
        t0 = datetime(2026, 1, 31, 12, 0, tzinfo=timezone.utc)
        self.insert(t0, sample(uptime_ms=1000))
        self.insert(t0 + timedelta(seconds=1), sample(uptime_ms=2000))
        headers, body = self.get("/api/history.csv")
        self.assertIn("attachment", headers["Content-Disposition"])
        rows = list(csv.DictReader(io.StringIO(body.decode("utf-8"))))
        self.assertEqual(len(rows), 4)
        self.assertEqual([row["uptime_ms"] for row in rows], ["1000", "1000", "2000", "2000"])
        self.assertEqual(rows[0]["current_a"], "0.42")
        self.assertEqual(rows[1]["current_a"], "")


if __name__ == "__main__":
    unittest.main()
