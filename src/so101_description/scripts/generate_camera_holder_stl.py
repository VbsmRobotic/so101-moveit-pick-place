#!/usr/bin/env python3
"""
Generate SO-ARM101 wrist camera holder STL (mm) without the horizontal bridge.

Author: Vahid Behtaji <vahidbehtaji2013@gmail.com>

Layout (matches reference doc screenshot):
  - Flat base plate with two gripper screw holes (mount face z = 0)
  - Vertical pillar from rear of base (no lateral bridge arm)
  - Angled top plate with central lens opening + four corner mount holes

Mount face center is placed at (30.365, 31.024, 0) mm so existing URDF visual
origin in camera_holder_macro.xacro stays valid.
"""

from __future__ import annotations

import struct
from pathlib import Path

import numpy as np

# Same anchor as camera_holder_macro.xacro visual origin (mm)
MOUNT_X = 30.365
MOUNT_Y = 31.024
MOUNT_Z = 0.0

# Angled plate pitch (rad) — ~42 deg, eye-in-hand view toward gripper jaws
PLATE_PITCH = 0.73
PLATE_RADIUS = 12.0
PLATE_HALF = 16.0
PLATE_THICK = 3.0
CORNER_HOLE_R = 1.6
SCREW_HOLE_R = 1.6
SCREW_SPACING = 14.0


def _transform(pts: np.ndarray, R: np.ndarray, t: np.ndarray) -> np.ndarray:
    return (pts @ R.T) + t


def _rotation_y(angle: float) -> np.ndarray:
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def _rotation_x(angle: float) -> np.ndarray:
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def _add_tri(tris: list, a, b, c) -> None:
    tris.append((np.array(a, dtype=np.float64), np.array(b, dtype=np.float64), np.array(c, dtype=np.float64)))


def box_tris(ox: float, oy: float, oz: float, sx: float, sy: float, sz: float) -> list:
    """Axis-aligned box; origin at min corner."""
    x1, y1, z1 = ox, oy, oz
    x2, y2, z2 = ox + sx, oy + sy, oz + sz
    v = [
        (x1, y1, z1),
        (x2, y1, z1),
        (x2, y2, z1),
        (x1, y2, z1),
        (x1, y1, z2),
        (x2, y1, z2),
        (x2, y2, z2),
        (x1, y2, z2),
    ]
    faces = [
        (0, 2, 1),
        (0, 3, 2),  # bottom z1
        (4, 5, 6),
        (4, 6, 7),  # top z2
        (0, 1, 5),
        (0, 5, 4),  # front y1
        (2, 3, 7),
        (2, 7, 6),  # back y2
        (0, 4, 7),
        (0, 7, 3),  # left x1
        (1, 2, 6),
        (1, 6, 5),  # right x2
    ]
    out = []
    for i, j, k in faces:
        _add_tri(out, v[i], v[j], v[k])
    return out


def cylinder_wall_tris(
    cx: float,
    cy: float,
    cz0: float,
    cz1: float,
    radius: float,
    segments: int = 24,
) -> list:
    """Open cylinder wall along Z (for screw/corner holes)."""
    out = []
    for i in range(segments):
        a0 = 2.0 * np.pi * i / segments
        a1 = 2.0 * np.pi * (i + 1) / segments
        x0, y0 = cx + radius * np.cos(a0), cy + radius * np.sin(a0)
        x1, y1 = cx + radius * np.cos(a1), cy + radius * np.sin(a1)
        p00 = (x0, y0, cz0)
        p01 = (x1, y1, cz0)
        p10 = (x0, y0, cz1)
        p11 = (x1, y1, cz1)
        _add_tri(out, p00, p01, p11)
        _add_tri(out, p00, p11, p10)
    return out


def ring_plate_tris(
    center: np.ndarray,
    R: np.ndarray,
    outer_half: float,
    inner_r: float,
    thickness: float,
    segments: int = 32,
) -> list:
    """Square plate with round central opening (built as frame + ring)."""
    out = []
    # Square frame bars (local coords before transform)
    bar = 5.0
    inner = inner_r + 1.5
    bars = [
        (-outer_half, -outer_half, -outer_half + inner, outer_half),  # bottom strip
        (-outer_half, outer_half - inner, outer_half, outer_half),
        (-outer_half, -outer_half, -outer_half, -outer_half + inner),  # left
        (outer_half - inner, outer_half, -outer_half, outer_half),
    ]
    for bx0, bx1, by0, by1 in bars:
        local = box_tris(bx0, by0, 0.0, bx1 - bx0, by1 - by0, thickness)
        for tri in local:
            pts = _transform(np.vstack(tri), R, center)
            _add_tri(out, pts[0], pts[1], pts[2])

    # Annulus around lens opening
    for i in range(segments):
        a0 = 2.0 * np.pi * i / segments
        a1 = 2.0 * np.pi * (i + 1) / segments
        for z0, z1 in ((0.0, thickness),):
            ri, ro = inner_r, inner_r + 2.5
            quad_local = np.array(
                [
                    [ri * np.cos(a0), ri * np.sin(a0), z0],
                    [ri * np.cos(a1), ri * np.sin(a1), z0],
                    [ro * np.cos(a1), ro * np.sin(a1), z0],
                    [ro * np.cos(a0), ro * np.sin(a0), z0],
                    [ri * np.cos(a0), ri * np.sin(a0), z1],
                    [ri * np.cos(a1), ri * np.sin(a1), z1],
                    [ro * np.cos(a1), ro * np.sin(a1), z1],
                    [ro * np.cos(a0), ro * np.sin(a0), z1],
                ]
            )
            quad = _transform(quad_local, R, center)
            _add_tri(out, quad[0], quad[1], quad[2])
            _add_tri(out, quad[0], quad[2], quad[3])
            _add_tri(out, quad[4], quad[6], quad[5])
            _add_tri(out, quad[4], quad[7], quad[6])
            _add_tri(out, quad[0], quad[4], quad[5])
            _add_tri(out, quad[0], quad[5], quad[1])
            _add_tri(out, quad[1], quad[5], quad[6])
            _add_tri(out, quad[1], quad[6], quad[2])
            _add_tri(out, quad[2], quad[6], quad[7])
            _add_tri(out, quad[2], quad[7], quad[3])
            _add_tri(out, quad[3], quad[7], quad[4])
            _add_tri(out, quad[3], quad[4], quad[0])
    return out


def base_with_screw_holes() -> list:
    """32 x 20 x 4 mm base; two through-holes along Z."""
    out = []
    # Split base around screw holes (x = ±7 mm)
    hx = SCREW_SPACING * 0.5
    gap = SCREW_HOLE_R * 2.4
    # Left / right of holes
    out += box_tris(-16.0, -10.0, 0.0, 16.0 - (hx + gap), 20.0, 4.0)
    out += box_tris(hx + gap, -10.0, 0.0, 16.0 - (hx + gap), 20.0, 4.0)
    # Between holes (front/back strips)
    out += box_tris(-hx - gap, -10.0, 0.0, 2 * (hx + gap), 10.0 - gap, 4.0)
    out += box_tris(-hx - gap, 10.0 - gap, 0.0, 2 * (hx + gap), gap, 4.0)
    # Cylindrical hole walls for visual
    for sx in (-hx, hx):
        out += cylinder_wall_tris(sx, 0.0, -0.5, 4.5, SCREW_HOLE_R)
    return out


def build_holder_tris() -> list:
    tris: list = []

    # --- Base (mount face z = 0) ---
    tris += base_with_screw_holes()

    # --- Vertical pillar (rear of base, no horizontal bridge) ---
    tris += box_tris(-6.0, -10.0, 4.0, 12.0, 8.0, 18.0)

    # --- Angled camera plate on pillar top ---
    pillar_top = np.array([0.0, -6.0, 22.0])
    R_pitch = _rotation_y(PLATE_PITCH)
    plate_center = pillar_top + R_pitch @ np.array([0.0, 0.0, PLATE_THICK * 0.5])
    tris += ring_plate_tris(
        plate_center,
        R_pitch,
        PLATE_HALF,
        PLATE_RADIUS,
        PLATE_THICK,
    )

    # Corner mount holes on plate (local +Z through plate)
    corners = [
        (PLATE_HALF - 4.0, PLATE_HALF - 4.0),
        (-PLATE_HALF + 4.0, PLATE_HALF - 4.0),
        (-PLATE_HALF + 4.0, -PLATE_HALF + 4.0),
        (PLATE_HALF - 4.0, -PLATE_HALF + 4.0),
    ]
    for lx, ly in corners:
        local = np.array([lx, ly, 0.0])
        world = plate_center + R_pitch @ local
        # Hole axis = plate normal (local +Z rotated)
        axis = R_pitch @ np.array([0.0, 0.0, 1.0])
        # Build short cylinder along axis via rotation from Z
        for tri in cylinder_wall_tris(0.0, 0.0, 0.0, PLATE_THICK + 1.0, CORNER_HOLE_R, 16):
            pts = np.vstack(tri)
            # rotate cylinder to plate normal
            z_axis = np.array([0.0, 0.0, 1.0])
            v = np.cross(z_axis, axis)
            s = np.linalg.norm(v)
            if s < 1e-9:
                R_h = np.eye(3)
            else:
                v /= s
                c = np.dot(z_axis, axis)
                vx = np.array(
                    [[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]]
                )
                R_h = np.eye(3) + vx + vx @ vx * (1 / (1 + c))
            pts = _transform(pts, R_h, world)
            _add_tri(tris, pts[0], pts[1], pts[2])

    # Translate so mount face center matches legacy STL anchor
    t = np.array([MOUNT_X, MOUNT_Y, MOUNT_Z])
    shifted = []
    for a, b, c in tris:
        shifted.append((a + t, b + t, c + t))
    return shifted


def write_binary_stl(triangles: list, path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("wb") as f:
        header = b"SO101 camera holder direct mount - no bridge" + b" " * (80 - 44)
        f.write(header[:80])
        f.write(struct.pack("<I", len(triangles)))
        for a, b, c in triangles:
            n = np.cross(b - a, c - a)
            norm = np.linalg.norm(n)
            if norm > 1e-12:
                n /= norm
            else:
                n = np.array([0.0, 0.0, 1.0])
            data = [
                float(n[0]),
                float(n[1]),
                float(n[2]),
                float(a[0]),
                float(a[1]),
                float(a[2]),
                float(b[0]),
                float(b[1]),
                float(b[2]),
                float(c[0]),
                float(c[1]),
                float(c[2]),
            ]
            f.write(struct.pack("<12f", *data))
            f.write(struct.pack("<H", 0))


def main() -> None:
    pkg = Path(__file__).resolve().parents[1]
    out = pkg / "meshes" / "sensors" / "SO-ARM101_camera_wrist_mount_direct.stl"
    tris = build_holder_tris()
    write_binary_stl(tris, out)
    verts = np.vstack([np.vstack(t) for t in tris])
    print(f"Wrote {out}")
    print(f"  triangles: {len(tris)}")
    print(f"  bbox min (mm): {verts.min(0)}")
    print(f"  bbox max (mm): {verts.max(0)}")
    print(f"  extents (mm): {verts.max(0) - verts.min(0)}")


if __name__ == "__main__":
    main()
