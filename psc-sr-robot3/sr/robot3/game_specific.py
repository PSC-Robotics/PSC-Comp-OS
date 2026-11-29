"""Game specific code."""
from __future__ import annotations

from typing import Iterable

# Marker sizes (the black square) in mm, from the PSC Robotics rulebook. Markers with
# other IDs aren't detected.
MARKER_SIZES: dict[Iterable[int], int] = {
    range(0, 20): 150,  # 0-19: the arena's wall markers
    range(20, 101): 80,  # 20-100: the tokens' markers
}
