"""Central thread-safe state object for BeamPilot.

Phase 0 only carries a heartbeat tick. Subsequent phases will add ego pose,
sensor frames, route, traffic info, etc. (see beampilot_technical_spec.md §10).
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass, field
from typing import Any


@dataclass
class BeamPilotState:
    started_at: float = field(default_factory=time.time)
    tick: int = 0
    engaged: bool = False
    system_status: str = "DISENGAGED"

    _lock: threading.Lock = field(default_factory=threading.Lock, repr=False, compare=False)

    def update(self, **kwargs: Any) -> None:
        with self._lock:
            for k, v in kwargs.items():
                if k.startswith("_"):
                    continue
                setattr(self, k, v)

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return {k: v for k, v in self.__dict__.items() if not k.startswith("_")}
