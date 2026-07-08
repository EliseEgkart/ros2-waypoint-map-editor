"""Occupancy-grid image editing helpers."""

from __future__ import annotations

import math
from typing import Tuple

from PIL import Image


OCCUPIED_PIXEL = 0
UNKNOWN_PIXEL = 205
FREE_PIXEL = 254

MAP_PAINT_VALUES = {
    "paint occupied": OCCUPIED_PIXEL,
    "paint unknown": UNKNOWN_PIXEL,
    "paint free": FREE_PIXEL,
}


def is_map_paint_mode(mode: str) -> bool:
    """Return true when a UI mode paints occupancy image pixels."""

    return mode in MAP_PAINT_VALUES


def paint_disc(image: Image.Image, center: Tuple[float, float],
               radius_pixels: int, value: int) -> int:
    """Paint a filled disc onto a grayscale image and return changed pixels."""

    if image.mode != "L":
        raise ValueError("Map painting requires an 8-bit grayscale image.")
    if radius_pixels < 0:
        raise ValueError("Paint radius must be non-negative.")
    if value < 0 or value > 255:
        raise ValueError("Paint value must be between 0 and 255.")

    cx, cy = center
    radius = max(0, int(radius_pixels))
    left = max(0, int(math.floor(cx - radius)))
    right = min(image.width - 1, int(math.ceil(cx + radius)))
    top = max(0, int(math.floor(cy - radius)))
    bottom = min(image.height - 1, int(math.ceil(cy + radius)))
    radius_squared = radius * radius
    changed = 0

    pixels = image.load()
    for y in range(top, bottom + 1):
        for x in range(left, right + 1):
            if (x - cx) * (x - cx) + (y - cy) * (y - cy) > radius_squared:
                continue
            if pixels[x, y] != value:
                pixels[x, y] = value
                changed += 1
    return changed

