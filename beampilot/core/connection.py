"""BeamNGpy connection layer.

Connects to an already-running BeamNG.tech instance (launch=False). The player
is expected to have started the game, loaded a level, and spawned a vehicle
before BeamPilot connects. BeamPilot never launches the game itself.
"""

from __future__ import annotations

import logging
import os
from typing import Optional

from beamngpy import BeamNGpy, Vehicle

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

    def connect(self) -> None:
        logger.info("Connecting to BeamNG.tech at %s:%d (home=%s)", self.host, self.port, self.home)
        self.bng.open(launch=False)
        self._connected = True
        logger.info("Connected.")

    def get_player_vehicle(self) -> Vehicle:
        """Return the player-controlled Vehicle.

        BeamNGpy doesn't expose a 'which one is the player driving' query
        directly — for Phase 0 we return the first vehicle in the scene and
        leave the spec's destination-bridge Lua call to identify the true ego
        for Phase 4 onwards.
        """
        vehicles = self.bng.scenario.get_current_vehicles()
        if not vehicles:
            raise RuntimeError(
                "No vehicles found in the scene. Spawn a vehicle in BeamNG.tech first."
            )
        vid, vehicle = next(iter(vehicles.items()))
        logger.info("Using vehicle %r as ego (Phase 0 heuristic: first in scene).", vid)
        return vehicle

    def close(self) -> None:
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
