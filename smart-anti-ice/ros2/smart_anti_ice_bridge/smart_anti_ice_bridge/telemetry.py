"""Pure mapping helpers shared by the ROS 2 node and its unit tests.

State numbers mirror anti_ice::State in firmware/include/controller.h and the
descriptions table in demo/app.js.
"""

from datetime import datetime, timezone

ZONE_COUNT = 2
ZONE_NAMES = ("gutter", "drain pipe")

STATE_NAMES = {
    0: "warm",
    1: "watching",
    2: "heating",
    3: "drying",
    4: "manual_off",
    5: "manual_on",
    6: "sensor_fault",
    7: "overheat",
    8: "blocked",
    9: "drain_support",
    10: "unexpected_current",
}

# States that require attention: sensor loss, overheat, blocked gutter and
# current detected while the output command is off.
ALARM_MESSAGES = {
    6: "sensor fault: temperature probe reading is invalid",
    7: "overheat: heating latched off until the cable cools down and is reset",
    8: "gutter blocked: drain pipe is unavailable for meltwater",
    10: "unexpected current detected while the output command is off",
}

def is_fresh(received_at, now=None, stale_after_s=4.0):
    """True when received_at is a timezone-aware ISO timestamp no older than stale_after_s."""
    now = now or datetime.now(timezone.utc)
    try:
        stamp = datetime.fromisoformat(received_at)
    except (TypeError, ValueError):
        return False
    if stamp.tzinfo is None or now.tzinfo is None:
        return False
    age = (now - stamp).total_seconds()
    return 0.0 <= age <= stale_after_s


def extract(payload, now=None, stale_after_s=4.0):
    """Split the hub's /api/latest payload into (sample, received_at, fresh).

    sample is None when the payload is not a usable two-zone telemetry record.
    """
    if not isinstance(payload, dict):
        return None, None, False
    sample = payload.get("sample")
    received_at = payload.get("received_at")
    zones = sample.get("zones") if isinstance(sample, dict) else None
    if not isinstance(zones, list) or len(zones) != ZONE_COUNT:
        return None, received_at, False
    if not all(isinstance(zone, dict) for zone in zones):
        return None, received_at, False
    return sample, received_at, is_fresh(received_at, now, stale_after_s)


def zone_status(sample, index, fresh=True):
    """Return (level, message) for one zone. level is OK, WARN or ERROR."""
    if not isinstance(sample, dict) or sample is None:
        return "ERROR", "no telemetry received from the hub"
    if not fresh:
        return "ERROR", "telemetry from the hub is stale"
    zone = sample["zones"][index]
    state = zone.get("state")
    name = STATE_NAMES.get(state, "unknown_state_%s" % state)
    if state in ALARM_MESSAGES:
        return "ERROR", "%s: %s" % (name, ALARM_MESSAGES[state])
    if zone.get("command_on"):
        return "OK", "%s: heating command active" % name
    return "OK", "%s: heating command off" % name


def zone_values(sample, index):
    """Flat key/value view of one zone, suitable for diagnostic_msgs/KeyValue."""
    zone = sample["zones"][index]
    state = zone.get("state")
    return {
        "zone": ZONE_NAMES[index],
        "state": str(STATE_NAMES.get(state, state)),
        "command_on": str(bool(zone.get("command_on"))),
        "wet": str(bool(zone.get("wet"))),
        "surface_c": str(zone.get("surface_c")),
        "cable_c": str(zone.get("cable_c")),
        "current_a": str(zone.get("current_a")),
    }

