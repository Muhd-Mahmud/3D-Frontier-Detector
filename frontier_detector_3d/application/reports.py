"""Transport-independent map availability and frontier publication records."""
from dataclasses import dataclass
from typing import Optional

from ..domain import FrontierDetectionResult, SparseVoxelGrid


@dataclass(frozen=True)
class MapSnapshot:
    grid: Optional[SparseVoxelGrid]
    state: str
    reason: str = ""
    occupied_stamp_ns: Optional[int] = None
    free_stamp_ns: Optional[int] = None

    @property
    def valid(self):
        return self.grid is not None and self.state == "ready"


@dataclass(frozen=True)
class FrontierReport:
    result: FrontierDetectionResult
    source: MapSnapshot
