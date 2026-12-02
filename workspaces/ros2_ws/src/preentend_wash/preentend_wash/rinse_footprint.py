"""Read the nozzle offsets and opening angles used by spray rendering."""
from dataclasses import dataclass
from pathlib import Path

import yaml

from .settings import vector


@dataclass(frozen=True)
class Nozzle:
    name: str
    origin: tuple[float, float, float]
    opening_deg: tuple[float, float]  # Full angles in the Z and Y directions.


def load_nozzles(path: Path, opening_deg):
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    outlets = data["outlets"]
    return tuple(
        Nozzle(f"{group}_{index}", tuple(vector(origin, "outlet center", 3, -10, 10)), opening_deg)
        for group, origins in outlets.items()
        for index, origin in enumerate(origins, 1)
    )
