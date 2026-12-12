"""
Small triangle meshes for world features: seeded rocks and an earth embankment, plus OBJ output.

Pure logic, no ROS imports; unit tested with pytest. Meshes are (vertices, uvs, faces) with one
uv per vertex and faces as vertex-index triples (counter-clockwise seen from outside).
"""

from dataclasses import dataclass
import math
from typing import List, Tuple

import numpy as np


@dataclass
class Mesh:
    """Triangle mesh: vertices (n, 3) m, uvs (n, 2), faces (m, 3) vertex indices."""

    vertices: np.ndarray
    uvs: np.ndarray
    faces: np.ndarray

    def normals(self) -> np.ndarray:
        """Per-vertex normals: area-weighted average of the adjacent face normals."""
        v = self.vertices
        face_n = np.cross(v[self.faces[:, 1]] - v[self.faces[:, 0]],
                          v[self.faces[:, 2]] - v[self.faces[:, 0]])
        normals = np.zeros_like(v)
        for corner in range(3):
            np.add.at(normals, self.faces[:, corner], face_n)
        length = np.linalg.norm(normals, axis=1, keepdims=True)
        return normals / np.where(length > 0, length, 1.0)

    def face_slopes_deg(self) -> np.ndarray:
        """Angle of each face to the horizontal, deg (0 = level, 90 = vertical)."""
        v = self.vertices
        n = np.cross(v[self.faces[:, 1]] - v[self.faces[:, 0]],
                     v[self.faces[:, 2]] - v[self.faces[:, 0]])
        n = n / np.linalg.norm(n, axis=1, keepdims=True)
        return np.degrees(np.arccos(np.clip(np.abs(n[:, 2]), 0.0, 1.0)))


def _icosphere(subdivisions: int) -> Tuple[np.ndarray, np.ndarray]:
    """Return a unit sphere from a subdivided icosahedron: (vertices, faces)."""
    t = (1.0 + math.sqrt(5.0)) / 2.0
    verts = [(-1, t, 0), (1, t, 0), (-1, -t, 0), (1, -t, 0), (0, -1, t), (0, 1, t),
             (0, -1, -t), (0, 1, -t), (t, 0, -1), (t, 0, 1), (-t, 0, -1), (-t, 0, 1)]
    faces = [(0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11), (1, 5, 9), (5, 11, 4),
             (11, 10, 2), (10, 7, 6), (7, 1, 8), (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8),
             (3, 8, 9), (4, 9, 5), (2, 4, 11), (6, 2, 10), (8, 6, 7), (9, 8, 1)]
    vertices = [np.array(v, dtype=float) / np.linalg.norm(v) for v in verts]
    for _ in range(subdivisions):
        cache = {}
        new_faces = []

        def midpoint(a: int, b: int) -> int:
            key = (min(a, b), max(a, b))
            if key not in cache:
                m = vertices[a] + vertices[b]
                vertices.append(m / np.linalg.norm(m))
                cache[key] = len(vertices) - 1
            return cache[key]
        for a, b, c in faces:
            ab, bc, ca = midpoint(a, b), midpoint(b, c), midpoint(c, a)
            new_faces += [(a, ab, ca), (b, bc, ab), (c, ca, bc), (ab, bc, ca)]
        faces = new_faces
    return np.array(vertices), np.array(faces, dtype=int)


def rock(rng: np.random.Generator, subdivisions: int = 2, roughness: float = 0.25,
         flatness: float = 0.6, base_cut: float = 0.55) -> Mesh:
    """
    Return a seeded lumpy rock: largest dimension 1 m, centred on x/y, bottom at z = 0.

    roughness scales the radial bumps, flatness squashes it vertically (1 = round), base_cut
    flattens the underside (share of the lower half kept) so it rests on the ground.
    """
    sphere, faces = _icosphere(subdivisions)
    radius = np.ones(len(sphere))
    for _ in range(6):                      # a few smooth random bumps
        direction = rng.normal(size=3)
        direction /= np.linalg.norm(direction)
        freq, phase, amp = rng.uniform(1.0, 3.0), rng.uniform(0, 2 * math.pi), rng.uniform(
            0.3, 1.0)
        radius += roughness * amp / 6.0 * np.cos(freq * sphere @ direction * math.pi + phase)
    stretch = np.array([rng.uniform(0.8, 1.2), rng.uniform(0.7, 1.1),
                        flatness * rng.uniform(0.8, 1.2)])
    v = sphere * radius[:, None] * stretch
    v[:, 2] = np.maximum(v[:, 2], -base_cut * stretch[2])
    v -= np.array([v[:, 0].mean(), v[:, 1].mean(), v[:, 2].min()])
    v /= np.ptp(v, axis=0).max()
    uvs = np.column_stack([np.arctan2(sphere[:, 1], sphere[:, 0]) / (2 * math.pi) + 0.5,
                           np.arccos(np.clip(sphere[:, 2], -1.0, 1.0)) / math.pi])
    return Mesh(v, uvs, faces)


def embankment(height_m: float, ramp_deg: float, back_deg: float, top_m: float, width_m: float,
               depth_m: float, texture_m: float) -> Mesh:
    """
    Return an earth embankment: ramp up along +x, flat top, slope down; z = 0 is ground level.

    The footprint at z = 0 is centred on x = y = 0. Faces continue below z = 0 to z = -depth_m
    at the same angles, so the model reaches into sloping ground without a gap. UVs repeat every
    texture_m metres. Flat-shaded (each face has its own vertices).
    """
    if not 0.0 < ramp_deg < 90.0 or not 0.0 < back_deg < 90.0:
        raise ValueError('slope angles must be between 0 and 90 deg')
    if min(height_m, top_m, width_m, texture_m) <= 0.0 or depth_m < 0.0:
        raise ValueError('sizes must be positive')
    up, down = math.tan(math.radians(ramp_deg)), math.tan(math.radians(back_deg))
    toe = -(height_m / up + top_m + height_m / down) / 2.0     # ramp foot at z = 0
    crest = toe + height_m / up
    profile = [(toe - depth_m / up, -depth_m), (crest, height_m), (crest + top_m, height_m),
               (crest + top_m + height_m / down + depth_m / down, -depth_m)]
    hw = width_m / 2.0
    verts: List[Tuple[float, float, float]] = []
    faces: List[Tuple[int, int, int]] = []

    def quad(points) -> None:
        base = len(verts)
        verts.extend(points)
        faces.extend([(base, base + 1, base + 2), (base, base + 2, base + 3)])
    for (xa, za), (xb, zb) in zip(profile, profile[1:]):         # ramp, top, back slope
        quad([(xa, -hw, za), (xb, -hw, zb), (xb, hw, zb), (xa, hw, za)])
    (xa, za), (xd, zd) = profile[0], profile[3]                  # bottom
    quad([(xa, -hw, za), (xd, -hw, zd), (xd, hw, zd), (xa, hw, za)])
    for y in (-hw, hw):                                          # side walls
        quad([(x, y, z) for x, z in profile])
    v = np.array(verts, dtype=float)
    uvs = np.empty((len(v), 2))
    uvs[:16] = v[:16, [0, 1]] / texture_m                         # top-down projection
    uvs[16:] = v[16:, [0, 2]] / texture_m                         # side projection
    return _outward(Mesh(v, uvs, np.array(faces, dtype=int)))


def _outward(mesh: Mesh) -> Mesh:
    """Flip faces whose normal points towards the mesh centre (convex meshes only)."""
    centre = mesh.vertices.mean(axis=0)
    faces = mesh.faces.copy()
    v = mesh.vertices
    for i, (a, b, c) in enumerate(faces):
        n = np.cross(v[b] - v[a], v[c] - v[a])
        if np.dot(n, (v[a] + v[b] + v[c]) / 3.0 - centre) < 0:
            faces[i] = (a, c, b)
    return Mesh(mesh.vertices, mesh.uvs, faces)


def obj_text(mesh: Mesh, name: str) -> str:
    """Return the mesh as Wavefront OBJ text with uvs and vertex normals."""
    lines = [f'# Generated by hrq_tools. {len(mesh.vertices)} vertices, '
             f'{len(mesh.faces)} faces.', f'o {name}']
    lines += [f'v {x:.5f} {y:.5f} {z:.5f}' for x, y, z in mesh.vertices]
    lines += [f'vt {u:.5f} {w:.5f}' for u, w in mesh.uvs]
    lines += [f'vn {x:.5f} {y:.5f} {z:.5f}' for x, y, z in mesh.normals()]
    lines += ['f ' + ' '.join(f'{i + 1}/{i + 1}/{i + 1}' for i in face) for face in mesh.faces]
    return '\n'.join(lines) + '\n'


def parse_obj(text: str) -> Mesh:
    """Read the vertices and triangles of an OBJ text (uvs set to zero; enough for geometry)."""
    vertices, faces = [], []
    for line in text.splitlines():
        if line.startswith('v '):
            vertices.append([float(v) for v in line.split()[1:4]])
        elif line.startswith('f '):
            idx = [int(token.split('/')[0]) - 1 for token in line.split()[1:]]
            faces.extend((idx[0], idx[k], idx[k + 1]) for k in range(1, len(idx) - 1))
    if not vertices or not faces:
        raise ValueError('OBJ text has no vertices or faces')
    v = np.array(vertices, dtype=float)
    return Mesh(v, np.zeros((len(v), 2)), np.array(faces, dtype=int))
