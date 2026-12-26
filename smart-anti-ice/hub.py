"""Read the ESP32 bench's USB telemetry and serve the local dashboard."""

import argparse
import csv
import io
import json
import logging
from pathlib import Path
import sqlite3
from contextlib import closing
from datetime import datetime, timedelta, timezone
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import math
from threading import Thread
import time
from urllib.parse import urlsplit


DEMO = Path(__file__).resolve().with_name("demo")
DEFAULT_RETENTION_DAYS = 30
# One row per second is roughly 30 MB per day, so prune periodically instead of on every insert.
PRUNE_EVERY_SAMPLES = 3600


def nullable_number(value):
    return value is None or (
        type(value) in (float, int) and -1e6 <= value <= 1e6 and math.isfinite(value)
    )


def parse_telemetry(line):
    if len(line) > 1024 or not line.endswith(b"\n"):
        return None
    try:
        sample = json.loads(line)
        if (sample["version"] != 1 or type(sample["uptime_ms"]) is not int
                or not 0 <= sample["uptime_ms"] <= 0xFFFFFFFF
                or not nullable_number(sample["air_c"])
                or not nullable_number(sample["humidity_pct"])
                or type(sample["precipitation"]) is not bool
                or not isinstance(sample["zones"], list) or len(sample["zones"]) != 2):
            return None
        for zone in sample["zones"]:
            if (type(zone["state"]) is not int or not 0 <= zone["state"] <= 10
                    or type(zone["command_on"]) is not bool or type(zone["wet"]) is not bool
                    or not nullable_number(zone["surface_c"]) or not nullable_number(zone["cable_c"])
                    or not nullable_number(zone.get("current_a", 0.0))):
                return None
    except (UnicodeError, ValueError, KeyError, TypeError):
        return None
    return sample


def initialize(db_path):
    with closing(sqlite3.connect(db_path)) as db, db:
        db.execute("PRAGMA journal_mode=WAL")
        db.execute("""CREATE TABLE IF NOT EXISTS telemetry (
            id INTEGER PRIMARY KEY,
            received_at TEXT NOT NULL,
            payload TEXT NOT NULL
        )""")
        db.execute("CREATE INDEX IF NOT EXISTS telemetry_received_at ON telemetry(received_at)")


def prune(db, retention_days, now=None):
    """Delete telemetry older than retention_days. Returns the number of removed rows."""
    if not retention_days or retention_days <= 0:
        return 0
    cutoff = (now or datetime.now(timezone.utc)) - timedelta(days=retention_days)
    return db.execute("DELETE FROM telemetry WHERE received_at < ?", (cutoff.isoformat(),)).rowcount


def record(port, db_path, retention_days=DEFAULT_RETENTION_DAYS):
    import serial

    stored = 0
    with closing(sqlite3.connect(db_path)) as db:
        while True:
            try:
                with serial.serial_for_url(port, baudrate=115200, timeout=1) as stream:
                    logging.info("USB telemetry connected: %s", port)
                    pending = bytearray()
                    while True:
                        pending.extend(stream.read_until(size=1024))
                        if len(pending) > 1024:
                            pending.clear()
                            continue
                        if not pending.endswith(b"\n"):
                            continue
                        sample = parse_telemetry(bytes(pending))
                        pending.clear()
                        if sample is None:
                            continue
                        timestamp = datetime.now(timezone.utc).isoformat()
                        with db:
                            db.execute(
                                "INSERT INTO telemetry (received_at, payload) VALUES (?, ?)",
                                (timestamp, json.dumps(sample, allow_nan=False)),
                            )
                            stored += 1
                            if stored % PRUNE_EVERY_SAMPLES == 0:
                                prune(db, retention_days)
            except (OSError, sqlite3.Error) as error:
                logging.warning("Telemetry unavailable: %s", error)
                time.sleep(2)


class Dashboard(SimpleHTTPRequestHandler):
    def __init__(self, *args, db_path, **kwargs):
        self.db_path = db_path
        super().__init__(*args, directory=str(DEMO), **kwargs)

    def serve_payload(self, data, mime, filename=None):
        body = data.encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        if filename:
            self.send_header("Content-Disposition", f'attachment; filename="{filename}"')
        self.end_headers()
        if self.command != "HEAD":
            self.wfile.write(body)

    def do_GET(self):
        path = urlsplit(self.path).path
        if path not in ("/api/latest", "/api/history.csv"):
            return super().do_GET()
        with closing(sqlite3.connect(self.db_path)) as db:
            if path == "/api/latest":
                row = db.execute(
                    "SELECT received_at, payload FROM telemetry ORDER BY id DESC LIMIT 1"
                ).fetchone()
                data = None if row is None else {"received_at": row[0], "sample": json.loads(row[1])}
                return self.serve_payload(json.dumps(data), "application/json")

            buffer = io.StringIO()
            writer = csv.writer(buffer)
            writer.writerow(("received_at", "uptime_ms", "air_c", "humidity_pct", "precipitation",
                             "zone", "state", "command_on", "wet", "surface_c", "cable_c",
                             "current_a"))
            rows = db.execute(
                "SELECT received_at, payload FROM telemetry ORDER BY id DESC LIMIT 3600"
            ).fetchall()
            for timestamp, payload in reversed(rows):
                sample = json.loads(payload)
                for index, zone in enumerate(sample["zones"], start=1):
                    writer.writerow((
                        timestamp, sample["uptime_ms"], sample["air_c"], sample["humidity_pct"],
                        sample["precipitation"], index, zone["state"], zone["command_on"],
                        zone["wet"], zone["surface_c"], zone["cable_c"], zone.get("current_a"),
                    ))
            return self.serve_payload(buffer.getvalue(), "text/csv", "smart-anti-ice-telemetry.csv")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--serial", required=True, help="ESP32 port, e.g. /dev/ttyUSB0 or COM5")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--db", type=Path, default=Path("telemetry.sqlite3"))
    parser.add_argument("--retention-days", type=int, default=DEFAULT_RETENTION_DAYS,
                        help="delete telemetry older than this many days; 0 keeps everything")
    args = parser.parse_args()
    if args.retention_days < 0:
        parser.error("--retention-days must be zero or positive")
    try:
        import serial  # noqa: F401
    except ImportError:
        parser.exit(1, "Install the serial reader with: python -m pip install pyserial==3.5\n")
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")
    initialize(args.db)
    with closing(sqlite3.connect(args.db)) as db, db:
        removed = prune(db, args.retention_days)
        if removed:
            logging.info("Pruned %d telemetry rows older than %d days", removed, args.retention_days)
    handler = partial(Dashboard, db_path=args.db)
    with ThreadingHTTPServer(("127.0.0.1", args.port), handler) as server:
        Thread(target=record, args=(args.serial, args.db, args.retention_days), daemon=True).start()
        print(f"http://127.0.0.1:{server.server_port}/?live", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
