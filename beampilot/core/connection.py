"""BeamNGpy connection layer + sensor lifecycle.

Connects to an already-running BeamNG.tech instance (launch=False). The player
is expected to have started the game, loaded a level, and spawned a vehicle
before BeamPilot connects. BeamPilot never launches the game itself.
"""

from __future__ import annotations

import logging
import os
from typing import Optional

from beamngpy import BeamNGpy, Vehicle
from beamngpy.sensors import Lidar

from beampilot.core.sensors import build_lidar_kwargs

logger = logging.getLogger(__name__)

DEFAULT_HOST = "localhost"
DEFAULT_PORT = 64256
DEFAULT_BEAMNG_HOME = r"C:\Users\initd\Documents\BeamNG.tech.v0.38.5.0"


class BeamPilotConnection:
    """Wraps a BeamNGpy session for the BeamPilot backend."""

    def __init__(
        self,
        host: str = DEFAULT_HOST,
        port: int = DEFAULT_PORT,
        home: Optional[str] = None,
    ) -> None:
        self.host = host
        self.port = port
        self.home = home or os.environ.get("BEAMNG_HOME", DEFAULT_BEAMNG_HOME)
        # quit_on_close=False is critical: BeamPilot connects to an externally
        # launched BeamNG instance (launch=False below). Without this, our
        # close() would send a quit_beamng RPC and kill the game on app shutdown.
        self.bng = BeamNGpy(host, port, home=self.home, quit_on_close=False)
        self._connected = False
        self._lidar: Optional[Lidar] = None

    def connect(self) -> None:
        logger.info("Connecting to BeamNG.tech at %s:%d (home=%s)", self.host, self.port, self.home)
        self.bng.open(launch=False)
        self._connected = True
        logger.info("Connected.")

    def get_player_vehicle(self) -> Vehicle:
        """Return the vehicle the player is currently driving.

        Works in both freeroam and loaded scenarios. The earlier
        `bng.scenario.get_current()` path raises `BNGValueError: No scenario
        loaded.` in freeroam — `bng.vehicles.*` is the freeroam-safe namespace.

        Two-step lookup:
          1. ``bng.vehicles.get_player_vehicle_id()`` → ``{"id": int, "vid": str}``
          2. ``bng.vehicles.get_current()`` → ``Dict[str, Vehicle]``
        """
        player_info = self.bng.vehicles.get_player_vehicle_id()
        if not player_info or "vid" not in player_info:
            raise RuntimeError(
                "No player vehicle found. Spawn a vehicle in BeamNG.tech first."
            )
        vid = player_info["vid"]

        vehicles = self.bng.vehicles.get_current()
        if vid not in vehicles:
            raise RuntimeError(
                f"Player vehicle {vid!r} not in connected vehicles dict "
                f"(available: {list(vehicles)}). This is unexpected — try respawning."
            )
        vehicle = vehicles[vid]

        # `get_current()` materialises the Vehicle objects but does NOT open
        # the per-vehicle VLUA socket — without this, `vehicle.poll_sensors()`
        # raises `BNGError: Not connected to the vehicle!`. Connect explicitly
        # if not already connected (idempotent).
        if not vehicle.is_connected():
            logger.info("Opening vehicle socket for %r", vid)
            vehicle.connect(self.bng)

        logger.info("Using player vehicle %r as ego.", vid)
        return vehicle

    def get_roads(self) -> dict:
        """Fetch all roads from the current level."""
        logger.info("Fetching road network...")
        roads = self.bng.get_roads()
        logger.info("Fetched %d roads.", len(roads))
        return roads

    def attach_lidar(self, vehicle: Vehicle) -> Lidar:
        """Attach a 360° LiDAR to the given vehicle and return the sensor handle."""
        if self._lidar is not None:
            logger.warning("LiDAR already attached; detaching previous instance first.")
            self.detach_lidar()
        logger.info("Attaching LiDAR sensor to vehicle %r", vehicle.vid)
        self._lidar = Lidar("beampilot_lidar", self.bng, vehicle, **build_lidar_kwargs())
        logger.info("LiDAR attached.")
        return self._lidar

    def detach_lidar(self) -> None:
        if self._lidar is None:
            return
        logger.info("Detaching LiDAR sensor.")
        try:
            self._lidar.remove()
        except Exception:
            logger.exception("Error removing LiDAR sensor")
        finally:
            self._lidar = None

    def close(self) -> None:
        self.detach_lidar()
        if not self._connected:
            return
        try:
            self.bng.close()
        except Exception:
            logger.exception("Error while closing BeamNGpy connection")
        finally:
            self._connected = False

    def __enter__(self) -> "BeamPilotConnection":
        self.connect()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()
