"""Small fixed-size vector helpers.

Purpose:  Fast 3-vector operations for code that runs every control tick.
Inputs:   3-vectors (anything indexable with three numbers).
Outputs:  numpy float arrays, shape (3,).
Status:   [NEW]
Port from: none

``numpy.cross`` handles arbitrary shapes and axes, and that generality costs
tens of microseconds per call; on 3-vectors the closed form is several times
faster and gives the same result.
"""
from __future__ import annotations

import math

import numpy as np

from cloversat.datatypes.vector_types import Vec3


def cross(a: Vec3, b: Vec3) -> Vec3:
    """Cross product ``a x b`` of two 3-vectors."""
    ax, ay, az = float(a[0]), float(a[1]), float(a[2])
    bx, by, bz = float(b[0]), float(b[1]), float(b[2])
    return np.array([ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx])


def norm3(v: Vec3) -> float:
    """Length of a 3-vector (``numpy.linalg.norm`` without its per-call cost)."""
    x, y, z = float(v[0]), float(v[1]), float(v[2])
    return math.sqrt(x * x + y * y + z * z)


def dot3(a: Vec3, b: Vec3) -> float:
    """Dot product of two 3-vectors."""
    return float(a[0]) * float(b[0]) + float(a[1]) * float(b[1]) + float(a[2]) * float(b[2])
