#!/usr/bin/env python3
"""
Simple blocky STL generator for custom chassis and arm mounting plates.
"""

import math
import os
import struct


def box_triangles(cx, cy, cz, sx, sy, sz):
    hx, hy, hz = sx / 2.0, sy / 2.0, sz / 2.0
    x0, x1 = cx - hx, cx + hx
    y0, y1 = cy - hy, cy + hy
    z0, z1 = cz - hz, cz + hz
    v = [
        (x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
        (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1),
    ]
    faces = [
        (0, 2, 1), (0, 3, 2),  # bottom
        (4, 5, 6), (4, 6, 7),  # top
        (0, 1, 5), (0, 5, 4),  # -y
        (2, 3, 7), (2, 7, 6),  # +y
        (0, 4, 7), (0, 7, 3),  # -x
        (1, 2, 6), (1, 6, 5),  # +x
    ]
    return [(v[a], v[b], v[c]) for a, b, c in faces]


def write_binary_stl(filepath, triangles):
    with open(filepath, "wb") as f:
        header = b"Custom DIY Chassis Mesh".ljust(80, b"\x00")
        f.write(header)
        f.write(struct.pack("<I", len(triangles)))
        for v1, v2, v3 in triangles:
            ux, uy, uz = v2[0] - v1[0], v2[1] - v1[1], v2[2] - v1[2]
            vx, vy, vz = v3[0] - v1[0], v3[1] - v1[1], v3[2] - v1[2]
            nx = uy * vz - uz * vy
            ny = uz * vx - ux * vz
            nz = ux * vy - uy * vx
            norm = math.sqrt(nx * nx + ny * ny + nz * nz) or 1.0
            f.write(struct.pack("<3f", nx / norm, ny / norm, nz / norm))
            f.write(struct.pack("<3f", *v1))
            f.write(struct.pack("<3f", *v2))
            f.write(struct.pack("<3f", *v3))
            f.write(struct.pack("<H", 0))


def main():
    script_dir = os.path.dirname(os.path.abspath(__file__))
    mesh_dir = os.path.normpath(os.path.join(script_dir, "..", "src", "mobile_manipulator", "meshes"))
    os.makedirs(mesh_dir, exist_ok=True)

    # 1. Two-tier flat DIY chassis (bottom deck + boxy middle electronics enclosure + top deck)
    chassis_tris = []
    chassis_tris += box_triangles(0.0, 0.0, -0.085, 0.60, 0.40, 0.03)  # Bottom acrylic/wood slab
    chassis_tris += box_triangles(0.0, 0.0,  0.000, 0.52, 0.34, 0.14)  # Center boxy body
    chassis_tris += box_triangles(0.0, 0.0,  0.085, 0.58, 0.38, 0.03)  # Top flat mounting deck
    write_binary_stl(os.path.join(mesh_dir, "custom_chassis.stl"), chassis_tris)

    # 2. Plain sharp-cornered square arm mounting plate
    plate_tris = box_triangles(0.0, 0.0, 0.015, 0.24, 0.22, 0.03)
    write_binary_stl(os.path.join(mesh_dir, "arm_mount_plate.stl"), plate_tris)

    # 3. Simple boxy vertical pedestal block with small base flange
    ped_tris = []
    ped_tris += box_triangles(0.0, 0.0, 0.01, 0.14, 0.14, 0.02)
    ped_tris += box_triangles(0.0, 0.0, 0.06, 0.10, 0.10, 0.08)
    write_binary_stl(os.path.join(mesh_dir, "arm_pedestal_base.stl"), ped_tris)

    print(f"Generated blocky DIY meshes in {mesh_dir}")


if __name__ == "__main__":
    main()
