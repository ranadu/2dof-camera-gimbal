"""
generate_stl.py
Generates parametric STL geometry for a 2-DOF camera gimbal.
All dimensions in mm. Run: python generate_stl.py
Requires: numpy-stl  (pip install numpy-stl)
"""

import numpy as np
from stl import mesh


def bevel_rect_plate(x, y, z, bevel=2.0):
    """
    Returns vertices and faces for a rectangular plate with chamfered corners.
    x, y: footprint dimensions (mm), z: thickness (mm), bevel: chamfer size (mm).
    The plate is centred at the origin in XY, bottom face at z=0.
    """
    b = bevel
    hx, hy = x / 2, y / 2

    # 8 top corners (chamfered) + 8 bottom corners
    top = np.array([
        [ hx - b,  hy,     z],
        [ hx,      hy - b, z],
        [ hx,     -hy + b, z],
        [ hx - b, -hy,     z],
        [-hx + b, -hy,     z],
        [-hx,     -hy + b, z],
        [-hx,      hy - b, z],
        [-hx + b,  hy,     z],
    ])
    bot = top.copy()
    bot[:, 2] = 0.0

    verts = np.vstack([top, bot])  # 0-7 top, 8-15 bottom

    faces = []

    # Top cap (fan from centre)
    for i in range(8):
        j = (i + 1) % 8
        faces.append([i, j, 8])  # dummy — will use proper fan
    # Proper top cap fan
    faces = []
    centre_top = 16
    centre_bot = 17
    verts = np.vstack([verts, [[0, 0, z]], [[0, 0, 0]]])

    for i in range(8):
        j = (i + 1) % 8
        faces.append([centre_top, j, i])        # top cap
        faces.append([i + 8, j + 8, centre_bot])  # bottom cap

    # Side quads (each as 2 triangles)
    for i in range(8):
        j = (i + 1) % 8
        ti, tj = i, j
        bi, bj = i + 8, j + 8
        faces.append([ti, bi, bj])
        faces.append([ti, bj, tj])

    return verts, np.array(faces)


def cylinder(radius, height, segments=24, z_offset=0.0):
    """Returns vertices and faces for a solid cylinder along Z."""
    angles = np.linspace(0, 2 * np.pi, segments, endpoint=False)
    top_ring = np.array([[radius * np.cos(a), radius * np.sin(a), z_offset + height]
                          for a in angles])
    bot_ring = np.array([[radius * np.cos(a), radius * np.sin(a), z_offset]
                          for a in angles])
    centre_top = np.array([[0, 0, z_offset + height]])
    centre_bot = np.array([[0, 0, z_offset]])

    verts = np.vstack([top_ring, bot_ring, centre_top, centre_bot])
    ct = segments * 2
    cb = segments * 2 + 1
    faces = []
    for i in range(segments):
        j = (i + 1) % segments
        # Top cap
        faces.append([ct, i, j])
        # Bottom cap
        faces.append([cb, j + segments, i + segments])
        # Side quads
        faces.append([i, i + segments, j + segments])
        faces.append([i, j + segments, j])
    return verts, np.array(faces)


def translate_verts(verts, dx=0, dy=0, dz=0):
    v = verts.copy()
    v[:, 0] += dx
    v[:, 1] += dy
    v[:, 2] += dz
    return v


def merge_meshes(parts):
    """parts: list of (verts, faces). Returns combined mesh."""
    all_verts = []
    all_faces = []
    offset = 0
    for v, f in parts:
        all_verts.append(v)
        all_faces.append(f + offset)
        offset += len(v)
    verts = np.vstack(all_verts)
    faces = np.vstack(all_faces)
    return verts, faces


def build_mesh(verts, faces):
    m = mesh.Mesh(np.zeros(len(faces), dtype=mesh.Mesh.dtype))
    for i, f in enumerate(faces):
        for j in range(3):
            m.vectors[i][j] = verts[f[j]]
    return m


def save(m, path):
    m.save(path)
    print(f"Saved: {path}")


# ---------------------------------------------------------------------------
# Part 1: base_mount.stl  — 120x80x6 mm plate with 4 corner standoffs
# ---------------------------------------------------------------------------
def make_base_mount(outpath):
    parts = []

    # Base plate with chamfered corners
    v, f = bevel_rect_plate(120, 80, 6, bevel=4.0)
    parts.append((v, f))

    # Four corner standoffs: 8mm dia, 15mm tall cylinders
    # Placed 12mm inset from each corner centre
    positions = [
        ( 48,  28),
        ( 48, -28),
        (-48,  28),
        (-48, -28),
    ]
    for (cx, cy) in positions:
        v, f = cylinder(4.0, 15, segments=20)
        v = translate_verts(v, cx, cy, 6)
        parts.append((v, f))

    verts, faces = merge_meshes(parts)
    m = build_mesh(verts, faces)
    save(m, outpath)


# ---------------------------------------------------------------------------
# Part 2: pitch_frame.stl  — U-frame 100x70 mm outer, 4mm wall, 50mm arms
# ---------------------------------------------------------------------------
def make_pitch_frame(outpath):
    parts = []
    wall = 4.0
    ox, oy = 100.0, 70.0   # outer footprint
    arm_h = 50.0

    # Bottom bar of the U  (full width, short height = wall thickness)
    v, f = bevel_rect_plate(ox, oy, wall, bevel=2.0)
    parts.append((v, f))

    # Left arm
    v, f = bevel_rect_plate(wall, oy, arm_h, bevel=1.5)
    v = translate_verts(v, -(ox / 2 - wall / 2), 0, wall)
    parts.append((v, f))

    # Right arm
    v, f = bevel_rect_plate(wall, oy, arm_h, bevel=1.5)
    v = translate_verts(v, (ox / 2 - wall / 2), 0, wall)
    parts.append((v, f))

    # Motor mount bosses on each arm (circular, 20mm dia, 8mm thick)
    for sign in [-1, 1]:
        v, f = cylinder(10.0, 8, segments=24)
        v = translate_verts(v, sign * (ox / 2 - wall / 2), 0, wall + arm_h / 2 - 4)
        parts.append((v, f))

    verts, faces = merge_meshes(parts)
    m = build_mesh(verts, faces)
    save(m, outpath)


# ---------------------------------------------------------------------------
# Part 3: roll_frame.stl  — smaller U-frame 80x50 mm, 4mm wall, 40mm arms
# ---------------------------------------------------------------------------
def make_roll_frame(outpath):
    parts = []
    wall = 4.0
    ox, oy = 80.0, 50.0
    arm_h = 40.0

    v, f = bevel_rect_plate(ox, oy, wall, bevel=2.0)
    parts.append((v, f))

    for sign in [-1, 1]:
        v, f = bevel_rect_plate(wall, oy, arm_h, bevel=1.5)
        v = translate_verts(v, sign * (ox / 2 - wall / 2), 0, wall)
        parts.append((v, f))

    # Motor mount boss
    for sign in [-1, 1]:
        v, f = cylinder(8.0, 7, segments=24)
        v = translate_verts(v, sign * (ox / 2 - wall / 2), 0, wall + arm_h / 2 - 3.5)
        parts.append((v, f))

    verts, faces = merge_meshes(parts)
    m = build_mesh(verts, faces)
    save(m, outpath)


# ---------------------------------------------------------------------------
# Part 4: camera_plate.stl  — 60x40x4 mm flat plate with central boss
# ---------------------------------------------------------------------------
def make_camera_plate(outpath):
    parts = []

    v, f = bevel_rect_plate(60, 40, 4, bevel=3.0)
    parts.append((v, f))

    # Central boss (20mm dia, 8mm thick)
    v, f = cylinder(10.0, 8, segments=24)
    v = translate_verts(v, 0, 0, 4)
    parts.append((v, f))

    verts, faces = merge_meshes(parts)
    m = build_mesh(verts, faces)
    save(m, outpath)


if __name__ == "__main__":
    import os
    base = os.path.dirname(os.path.abspath(__file__))

    make_base_mount(os.path.join(base, "base_mount.stl"))
    make_pitch_frame(os.path.join(base, "pitch_frame.stl"))
    make_roll_frame(os.path.join(base, "roll_frame.stl"))
    make_camera_plate(os.path.join(base, "camera_plate.stl"))

    print("\nAll STL parts generated.")
    print("Open in MeshLab, PrusaSlicer, or upload to GitHub for the 3D viewer.")
