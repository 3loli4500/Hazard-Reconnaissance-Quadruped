"""
Small triangle meshes for world features and objects, plus OBJ output.

World features: seeded rocks and an earth embankment. Objects (T4): hazards (anti-tank and
anti-personnel mine, UXO shell) and distractors (can, bottle, tyre), built at real size by
revolving a profile around the z axis.

Pure logic, no ROS imports; unit tested with pytest. Meshes are (vertices, uvs, faces) with one
uv per vertex and faces as vertex-index triples (counter-clockwise seen from outside).
"""

from dataclasses import dataclass
import math
from typing import Dict, List, Optional, Sequence, Tuple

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


Profile = Sequence[Tuple[float, float]]


def lathe(profile: Profile, segments: int = 32) -> Mesh:
    """
    Revolve a profile of (radius, z) points around the z axis into a closed mesh.

    The profile runs from bottom to top and starts and ends on the axis (radius 0), so the mesh is
    closed. Repeat a point to get a hard edge there (the copies get separate normals).
    """
    if len(profile) < 3 or profile[0][0] != 0.0 or profile[-1][0] != 0.0:
        raise ValueError('a profile needs 3 or more points and must start and end on the axis')
    if segments < 3 or any(r < 0.0 for r, _ in profile):
        raise ValueError('need 3 or more segments and no negative radius')
    arc = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(np.array(profile), axis=0).T))])
    arc /= arc[-1] if arc[-1] > 0 else 1.0
    verts, uvs, rings = [], [], []
    for (r, z), v in zip(profile, arc):
        start = len(verts)
        count = 1 if r == 0.0 else segments
        for j in range(count):
            theta = 2.0 * math.pi * j / segments
            verts.append((r * math.cos(theta), r * math.sin(theta), z))
            uvs.append((j / segments, v))
        rings.append(list(range(start, start + count)))
    faces = []
    for low, high in zip(rings, rings[1:]):
        for j in range(segments):
            a, b = low[j % len(low)], low[(j + 1) % len(low)]
            d, c = high[j % len(high)], high[(j + 1) % len(high)]
            if a != b:
                faces.append((a, b, c))
            if c != d:
                faces.append((a, c, d))
    return Mesh(np.array(verts, dtype=float), np.array(uvs, dtype=float),
                np.array(faces, dtype=int))


def torus(major_m: float, radial_m: float, vertical_m: float, segments: int = 32,
          sides: int = 16) -> Mesh:
    """Return a ring lying flat (an elliptic cross-section), centred on x/y, bottom at z = 0."""
    if min(major_m - radial_m, radial_m, vertical_m) <= 0.0:
        raise ValueError('torus sizes must be positive and the hole must stay open')
    verts, uvs, faces = [], [], []
    for i in range(segments):
        u = 2.0 * math.pi * i / segments
        for j in range(sides):
            w = 2.0 * math.pi * j / sides
            radius = major_m + radial_m * math.cos(w)
            verts.append((radius * math.cos(u), radius * math.sin(u),
                          vertical_m * (1.0 + math.sin(w))))
            uvs.append((i / segments, j / sides))
    for i in range(segments):
        for j in range(sides):
            a = i * sides + j
            b = ((i + 1) % segments) * sides + j
            c = ((i + 1) % segments) * sides + (j + 1) % sides
            d = i * sides + (j + 1) % sides
            faces += [(a, b, c), (a, c, d)]
    return Mesh(np.array(verts, dtype=float), np.array(uvs, dtype=float),
                np.array(faces, dtype=int))


def _turned(vertices: np.ndarray) -> np.ndarray:
    return vertices[:, [2, 1, 0]] * np.array([1.0, 1.0, -1.0])     # rotate +90 deg about y


def lay_down(mesh: Mesh, reference: Optional[Mesh] = None) -> Mesh:
    """
    Turn an upright mesh onto its side (its axis along x), centred on x/y, bottom at z = 0.

    With a reference mesh, centre and ground the reference instead and move this mesh with it, so
    the parts of one object stay together.
    """
    ref = _turned((reference or mesh).vertices)
    shift = np.array([(ref[:, 0].min() + ref[:, 0].max()) / 2.0, 0.0, ref[:, 2].min()])
    return Mesh(_turned(mesh.vertices) - shift, mesh.uvs.copy(), mesh.faces.copy())


def band(radius_m: float, z0_m: float, z1_m: float, segments: int = 32) -> Mesh:
    """Open tube around the z axis from z0 to z1, faces outward (a label wrapped on a body)."""
    verts, uvs, faces = [], [], []
    for j in range(segments):
        theta = 2.0 * math.pi * j / segments
        for z, v in ((z0_m, 0.0), (z1_m, 1.0)):
            verts.append((radius_m * math.cos(theta), radius_m * math.sin(theta), z))
            uvs.append((j / segments, v))
    for j in range(segments):
        a, d = 2 * j, 2 * j + 1
        b, c = 2 * ((j + 1) % segments), 2 * ((j + 1) % segments) + 1
        faces += [(a, b, c), (a, c, d)]
    return Mesh(np.array(verts, dtype=float), np.array(uvs, dtype=float),
                np.array(faces, dtype=int))


def at_mine(diameter_m: float, height_m: float, fuze_diameter_m: float,
            fuze_height_m: float) -> Mesh:
    """Anti-tank style mine: a flat disc with bevelled edges and a round fuze on top."""
    r, body, f = diameter_m / 2.0, height_m - fuze_height_m, fuze_diameter_m / 2.0
    bevel = min(0.02, body / 4.0)
    return lathe([(0.0, 0.0), (r - bevel, 0.0), (r - bevel, 0.0), (r, bevel), (r, body - bevel),
                  (r, body - bevel), (r - 2 * bevel, body), (r - 2 * bevel, body), (f, body),
                  (f, body), (f, height_m), (f, height_m), (0.0, height_m)])


def ap_mine(diameter_m: float, height_m: float, plate_diameter_m: float,
            plate_height_m: float) -> Mesh:
    """Anti-personnel style mine: a small cylinder with a raised pressure plate."""
    r, body, p = diameter_m / 2.0, height_m - plate_height_m, plate_diameter_m / 2.0
    return lathe([(0.0, 0.0), (r, 0.0), (r, 0.0), (r, body), (r, body), (p, body), (p, body),
                  (p, height_m), (p, height_m), (0.0, height_m)])


def uxo_shell(diameter_m: float, length_m: float, nose_m: float, steps: int = 8) -> Mesh:
    """Artillery shell lying on its side: a body with a driving band and an ogive nose."""
    r, body = diameter_m / 2.0, length_m - nose_m
    band = (min(0.03, body / 6.0), min(0.06, body / 3.0))
    profile = [(0.0, 0.0), (0.92 * r, 0.0), (0.92 * r, 0.0), (r, 0.01),
               (r, band[0]), (r, band[0]), (1.04 * r, band[0]), (1.04 * r, band[1]),
               (1.04 * r, band[1]), (r, band[1]), (r, body)]
    for k in range(1, steps):                      # tangent ogive from the body to a blunt tip
        phi = (math.pi / 2.0) * k / steps
        profile.append((max(r * math.cos(phi), 0.12 * r), body + nose_m * math.sin(phi)))
    profile += [(0.12 * r, length_m), (0.12 * r, length_m), (0.0, length_m)]
    return lay_down(lathe(profile))


def can(diameter_m: float, height_m: float) -> Mesh:
    """Drinks can lying on its side, with rolled rims."""
    r, rim = diameter_m / 2.0, min(0.008, height_m / 10.0)
    return lay_down(lathe([(0.0, rim / 2.0), (0.85 * r, rim / 2.0), (0.85 * r, 0.0),
                           (0.85 * r, 0.0), (r, rim), (r, height_m - rim), (0.85 * r, height_m),
                           (0.85 * r, height_m), (0.85 * r, height_m - rim / 2.0),
                           (0.0, height_m - rim / 2.0)]))


def bottle(diameter_m: float, height_m: float, neck_diameter_m: float) -> Dict[str, Mesh]:
    """
    Plastic drinks bottle lying on its side, in three parts with their own colours.

    body: the bottle with two grip ridges, shoulder and neck (also the collision shape);
    label: a printed band wrapped around the middle; cap: the screw cap on the neck.
    """
    r, n, h = diameter_m / 2.0, neck_diameter_m / 2.0, height_m
    body = lathe([(0.0, 0.0), (0.85 * r, 0.0), (r, 0.04 * h),
                  (r, 0.10 * h), (0.93 * r, 0.12 * h), (r, 0.14 * h),          # grip ridges
                  (r, 0.16 * h), (0.93 * r, 0.18 * h), (r, 0.20 * h),
                  (r, 0.60 * h), (0.80 * r, 0.75 * h), (n, 0.86 * h), (n, 0.90 * h),
                  (0.0, 0.90 * h)])
    label = band(1.02 * r, 0.26 * h, 0.52 * h)
    cap = lathe([(0.0, 0.88 * h), (1.15 * n, 0.88 * h), (1.15 * n, 0.88 * h), (1.15 * n, h),
                 (1.15 * n, h), (0.0, h)])
    return {name: lay_down(part, body) for name, part in
            (('body', body), ('label', label), ('cap', cap))}


def tyre(diameter_m: float, width_m: float, rim_diameter_m: float) -> Mesh:
    """Car tyre lying flat: a ring of the given outer diameter, tread width and hole size."""
    radial = (diameter_m - rim_diameter_m) / 4.0
    return torus(rim_diameter_m / 2.0 + radial, radial, width_m / 2.0)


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
