"""Events of a hand scenario: what happened when, as ground truth for the analysis."""
from __future__ import annotations

from dataclasses import dataclass, field
import json
from typing import Any, Dict


@dataclass(frozen=True, order=True)
class Event:
    """
    Something that happens at time t (s, scenario time) in a hand scenario.

    kind: e.g. 'phase', 'perturbation', 'start', 'end'; data: JSON-serialisable details.
    Events sort by time, then kind.
    """

    t: float
    kind: str
    data: Dict[str, Any] = field(default_factory=dict, compare=False)

    def to_json(self, **extra: Any) -> str:
        """JSON object with t, kind, the data, and any extra fields (e.g. a ROS stamp)."""
        return json.dumps({'t': self.t, 'kind': self.kind, **self.data, **extra},
                          sort_keys=True)
