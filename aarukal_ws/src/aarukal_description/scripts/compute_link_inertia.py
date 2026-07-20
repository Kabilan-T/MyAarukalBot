#!/usr/bin/env python3
"""Compute link inertial properties from the description meshes.

Each mesh is treated as a closed surface enclosing a solid of uniform density.
Volume, centre of mass and the inertia tensor are obtained exactly for that
polyhedron by summing signed tetrahedra formed by each triangle and the origin,
then scaling the density so the link reaches its assigned mass.

Masses are assigned, not derived: the geometry cannot know that a bracket has a
54.6 g servo bolted inside it. See the table below for where they come from.

Prints xacro-ready <inertial> blocks. Run from anywhere:

    python3 aarukal_ws/src/aarukal_description/scripts/compute_link_inertia.py
"""

from __future__ import annotations

import struct
from pathlib import Path

import numpy as np

MESH_DIR = Path(__file__).resolve().parent.parent / "meshes"

# link -> (mesh, mass [kg], visual origin offset in the link frame)
#
# Masses follow the real PhantomX AX Metal Hexapod: 18 x AX-12A at 54.6 g each
# (983 g), an 11.1 V 4500 mAh LiPo (~330 g), the ArbotiX controller (~40 g) and
# aluminium brackets, giving roughly 2.2 kg total. A joint's servo is counted
# against the parent link that carries it, so the tibia has none.
LINKS = {
    "body_link":    ("body.STL",    0.850, np.array([0.0,  0.0,    0.0])),
    "coxa":         ("connect.STL", 0.070, np.array([0.0, -0.0252, 0.0])),
    "coxa_bracket": ("connect.STL", 0.030, np.array([0.0, -0.0252, 0.0])),
    "femur":        ("thigh_l.STL", 0.090, np.array([0.0,  0.0,    0.0])),
    "tibia":        ("tibia_l.STL", 0.045, np.array([0.0,  0.0,    0.0])),
}


def load_stl(path: Path) -> np.ndarray:
    """Return an (n, 3, 3) array of triangle vertices."""
    data = path.read_bytes()
    if data[:5].lower().lstrip() == b"solid" and b"facet" in data[:512]:
        verts = [
            [float(x) for x in line.split()[-3:]]
            for line in data.decode("ascii", "replace").splitlines()
            if line.strip().startswith("vertex")
        ]
        return np.asarray(verts, dtype=float).reshape(-1, 3, 3)

    count = struct.unpack("<I", data[80:84])[0]
    raw = np.frombuffer(data, dtype=np.uint8, count=count * 50, offset=84)
    floats = raw.reshape(count, 50)[:, 12:48].copy().view("<f4")
    return floats.reshape(count, 3, 3).astype(float)


def solid_properties(tris: np.ndarray) -> tuple[float, np.ndarray, np.ndarray]:
    """Volume, centre of mass and covariance about the COM, at unit density.

    For a tetrahedron with one vertex at the origin and the others at a, b, c,
    the second moment integral is

        int x x^T dV = V/20 * [ a a^T + b b^T + c c^T + s s^T ],  s = a + b + c

    which is the n = 3 case of the general simplex identity. Summing the signed
    contributions over a closed surface leaves only the enclosed solid.
    """
    a, b, c = tris[:, 0], tris[:, 1], tris[:, 2]

    vols = np.einsum("ij,ij->i", a, np.cross(b, c)) / 6.0
    volume = vols.sum()

    centroids = (a + b + c) / 4.0
    com = (vols[:, None] * centroids).sum(axis=0) / volume

    s = a + b + c
    outer = (
        np.einsum("ij,ik->ijk", a, a)
        + np.einsum("ij,ik->ijk", b, b)
        + np.einsum("ij,ik->ijk", c, c)
        + np.einsum("ij,ik->ijk", s, s)
    )
    covariance = (vols[:, None, None] * outer / 20.0).sum(axis=0)

    # parallel axis, from the origin to the centre of mass
    covariance -= volume * np.outer(com, com)

    return volume, com, covariance


def inertia_tensor(covariance: np.ndarray, density: float) -> np.ndarray:
    cov = covariance * density
    return np.trace(cov) * np.eye(3) - cov


def check(name: str, mass: float, tensor: np.ndarray) -> None:
    principal = np.sort(np.linalg.eigvalsh(tensor))
    if principal[0] <= 0:
        print(f"  !! {name}: non positive-definite")
    if principal[0] + principal[1] < principal[2]:
        print(f"  !! {name}: violates the triangle inequality")
    radius = np.sqrt(np.trace(tensor) / (2.0 * mass))
    print(f"  radius of gyration {radius * 1000:.1f} mm")


def main() -> None:
    for link, (mesh, mass, offset) in LINKS.items():
        tris = load_stl(MESH_DIR / mesh)
        volume, com, covariance = solid_properties(tris)
        density = mass / volume
        tensor = inertia_tensor(covariance, density)
        origin = com + offset

        print(f"\n<!-- {link}: {mesh}, {mass * 1000:.0f} g, "
              f"{volume * 1e6:.1f} cm^3 solid, {density:.0f} kg/m^3 -->")
        print('    <inertial>')
        print(f'      <origin xyz="{origin[0]:.6f} {origin[1]:.6f} '
              f'{origin[2]:.6f}" rpy="0 0 0"/>')
        print(f'      <mass value="{mass:.4f}"/>')
        print(f'      <inertia ixx="{tensor[0, 0]:.3e}" '
              f'ixy="{tensor[0, 1]:.3e}" ixz="{tensor[0, 2]:.3e}"')
        print(f'               iyy="{tensor[1, 1]:.3e}" '
              f'iyz="{tensor[1, 2]:.3e}" izz="{tensor[2, 2]:.3e}"/>')
        print('    </inertial>')
        check(link, mass, tensor)


if __name__ == "__main__":
    main()
