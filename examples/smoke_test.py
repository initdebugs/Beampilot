"""Phase 0 smoke test.

Verifies the BeamNGpy connection works end-to-end.

Prerequisites:
  1. BeamNG.tech is running.
  2. A level is loaded with at least one spawned vehicle.

Usage:
  python examples/smoke_test.py
"""

from __future__ import annotations

import logging
import sys

from beampilot.core.connection import BeamPilotConnection

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
)


def main() -> int:
    print("BeamPilot Phase 0 smoke test")
    print("=" * 40)

    conn = BeamPilotConnection()

    try:
        conn.connect()
    except Exception as e:
        print(f"\n[FAIL] Connection failed: {e}", file=sys.stderr)
        print(
            "Check that BeamNG.tech is running on port 64256 and that the "
            "home path in beampilot/core/connection.py matches your install.",
            file=sys.stderr,
        )
        return 1

    try:
        vehicle = conn.get_player_vehicle()
        print(f"\nFound vehicle: vid={vehicle.vid!r}")

        # Populate vehicle.state with a sensor poll.
        try:
            vehicle.poll_sensors()
        except AttributeError:
            vehicle.sensors.poll()

        pos = vehicle.state.get("pos")
        vel = vehicle.state.get("vel")
        direction = vehicle.state.get("dir")
        print(f"  position : {pos}")
        print(f"  velocity : {vel}")
        print(f"  heading  : {direction}")
        print("\n[OK] Connection works.")
    except Exception as e:
        print(f"\n[FAIL] Vehicle query failed: {e}", file=sys.stderr)
        return 1
    finally:
        conn.close()

    return 0


if __name__ == "__main__":
    sys.exit(main())
