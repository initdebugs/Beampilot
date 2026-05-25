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
        self.bng = BeamNGpy(host, port, home=self.home)
        self._connected = False
        self._lidar: Optional[Lidar] = None

    def connect(self) -> None:
        logger.info("Connecting to BeamNG.tech at %s:%d (home=%s)", self.host, self.port, self.home)
        self.bng.open(launch=False)
        self._connected = True
        logger.info("Connected.")

    def get_player_vehicle(self) -> Vehicle:
        """Return the player-controlled Vehicle.

        BeamNGpy doesn't directly expose 'which one is the player driving';
        for Phase 1 we return the first vehicle in the scene and assume
        the player just spawned one.

        Uses `bng.scenario.get_current()` to materialise the active scenario,
        then reads its `vehicles` dict. (There is no `get_current_vehicles`
        method on `ScenarioApi` in BeamNGpy 1.35.1 — `get_vehicle(vid)` is
        single-lookup only.)
        """
        scenario = self.bng.scenario.get_current(connect=True)
        if not scenario.vehicles:
            raise RuntimeError(
                "No vehicle found in the scene. Spawn one in BeamNG.tech first."
            )
        vid, vehicle = next(iter(scenario.vehicles.items()))
        logger.info("Using vehicle %r as ego (Phase 1 heuristic: first in scene).", vid)
        return vehicle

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
