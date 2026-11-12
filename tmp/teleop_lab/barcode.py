"""Frame index stamped into the luma plane, so any transport and decoder can be measured alike."""

import numpy as np

BLOCK = 16
BITS = 32


def _check(index):
    return (index ^ (index >> 8) ^ (index >> 16)) & 0xFF


def stamp(y_plane, width, index):
    word = (index & 0xFFFFFF) << 8 | _check(index & 0xFFFFFF)
    rows = y_plane[: BLOCK * width].reshape(BLOCK, width)
    for bit in range(BITS):
        rows[:, bit * BLOCK : (bit + 1) * BLOCK] = 235 if word >> (BITS - 1 - bit) & 1 else 16


def read(y_plane, width):
    """Returns the index, or None when the stamp does not survive (a corrupted frame)."""
    rows = np.frombuffer(y_plane, np.uint8, BLOCK * width).reshape(BLOCK, width)
    inner = rows[4:12, : BITS * BLOCK].reshape(8, BITS, BLOCK)[:, :, 4:12]
    word = 0
    for value in inner.mean(axis=(0, 2)):
        word = word << 1 | int(value > 125)
    index = word >> 8
    return index if word & 0xFF == _check(index) else None
