#!/usr/bin/env python3
"""
stl_splitter - Scompone un modello STL in parti stampabili separatamente,
aggiungendo pin di giunzione (o i fori per pin separati) sulle facce di taglio.

Esempi:
    # Tagli automatici per stare in un piatto 220x220x250 mm
    python stl_splitter.py modello.stl --bed 220 220 250

    # Taglio a metà altezza, pin integrati (maschio su una parte, foro sull'altra)
    python stl_splitter.py modello.stl --cut-z 50% --pins integrated

    # Info sulle dimensioni del modello
    python stl_splitter.py modello.stl --info
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import manifold3d as m3d
import shapely
import trimesh
from shapely.geometry import Polygon, MultiPolygon
from shapely.ops import polylabel

SEGMENTS = 48          # segmenti per le circonferenze di pin e fori
EPS_SLICE = 0.05       # mm: distanza dal piano per le sezioni "a filo"
TOUCH_TOL = 1e-3       # mm: tolleranza per capire se una parte tocca un piano


# ----------------------------------------------------------------------------
# Strutture dati
# ----------------------------------------------------------------------------
@dataclass
class CutPlane:
    normal: np.ndarray      # versore
    offset: float           # distanza dall'origine lungo la normale
    label: str
    # --- taglio limitato a un riquadro (opzionale) ---------------------------
    # Il rettangolo w x h sul piano è centrato in `center`, con lati lungo u e n x u.
    # mode="piece": il piano taglia solo i pezzi che lo attraversano dentro il
    #   rettangolo; si stacca l'intero pezzo dal lato `side` (es. una sola gamba).
    # mode="box": si stacca solo il materiale nel parallelepipedo rettangolo x `depth`.
    # side: +1 verso la normale, -1 opposto, 0 = scelta automatica.
    bounded: bool = False
    mode: str = "piece"
    center: np.ndarray | None = None
    u: np.ndarray | None = None
    w: float = 0.0
    h: float = 0.0
    depth: float = 0.0
    side: int = 1

    @property
    def origin(self) -> np.ndarray:
        return self.normal * self.offset

    def to_local(self) -> np.ndarray:
        """Matrice 4x4 che porta il piano su z=0 con normale +Z."""
        rot = trimesh.geometry.align_vectors(self.normal, [0, 0, 1])
        return rot @ trimesh.transformations.translation_matrix(-self.origin)

    def frame(self) -> np.ndarray:
        """Matrice 4x4 locale->mondo del riquadro: colonne u, v, n e centro."""
        n = self.normal
        u = np.asarray(self.u if self.u is not None else [1, 0, 0], dtype=float)
        u = u - (u @ n) * n
        if np.linalg.norm(u) < 1e-9:          # u parallelo alla normale: scegline un altro
            u = np.cross(n, [0, 0, 1] if abs(n[2]) < 0.9 else [1, 0, 0])
        u /= np.linalg.norm(u)
        F = np.eye(4)
        F[:3, 0], F[:3, 1], F[:3, 2] = u, np.cross(n, u), n
        F[:3, 3] = self.center if self.center is not None else self.origin
        return F

    def region(self, side: int | None = None) -> m3d.Manifold:
        """Solido del materiale da staccare (tagli limitati in modalità box)."""
        side = self.side if side is None else side
        z0 = 0.0 if side >= 0 else -self.depth
        box = m3d.Manifold.cube((self.w, self.h, self.depth)).translate((-self.w / 2, -self.h / 2, z0))
        return box.transform(T34(self.frame()))

    def rect_local(self):
        """Rettangolo del taglio nelle coordinate 2D di to_local() (None se il piano è infinito)."""
        if not self.bounded:
            return None
        F, L = self.frame(), self.to_local()
        pts = [L @ F @ np.array([sx * self.w / 2, sy * self.h / 2, 0, 1])
               for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        return Polygon([(p[0], p[1]) for p in pts])


@dataclass
class Face:
    plane_idx: int
    outward: np.ndarray     # normale uscente della faccia di taglio
    area: float
    male: bool = False      # True se su questa faccia ci sono pin sporgenti


@dataclass
class Part:
    man: m3d.Manifold
    faces: list[Face] = field(default_factory=list)
    name: str = ""


@dataclass
class Settings:
    mode: str = "separate"   # separate | integrated | none
    pin_d: float = 5.0
    pin_len: float = 12.0
    clearance: float = 0.15  # gioco radiale
    wall: float = 1.6        # parete minima attorno ai fori
    floor: float = 0.8       # fondo minimo sotto i fori
    chamfer: float = 0.4
    max_pins: int = 4
    pins_per_face: int | None = None
    area_per_pin: float = 1500.0

    @property
    def hole_r(self) -> float:
        return self.pin_d / 2 + self.clearance

    @property
    def hole_depth(self) -> float:
        # profondità del foro su ciascun lato rispetto al piano (0.5 mm di agio in fondo)
        return self.pin_len / 2 + 0.5

    @property
    def keepout(self) -> float:
        """Raggio di erosione della sezione per garantire la parete laterale."""
        return self.hole_r + self.chamfer + self.wall


# ----------------------------------------------------------------------------
# Conversioni
# ----------------------------------------------------------------------------
def trimesh_to_manifold(mesh: trimesh.Trimesh) -> m3d.Manifold:
    mm = m3d.Mesh(vert_properties=np.ascontiguousarray(mesh.vertices, dtype=np.float32),
                  tri_verts=np.ascontiguousarray(mesh.faces, dtype=np.uint32))
    return m3d.Manifold(mm)


def manifold_to_trimesh(man: m3d.Manifold) -> trimesh.Trimesh:
    mm = man.to_mesh()
    verts = np.asarray(mm.vert_properties)[:, :3]
    return trimesh.Trimesh(vertices=verts, faces=np.asarray(mm.tri_verts), process=True)


def T34(mat4: np.ndarray) -> np.ndarray:
    return np.ascontiguousarray(mat4[:3, :], dtype=np.float64)


class MeshError(ValueError):
    pass


def load_mesh(path: Path | None = None, data: bytes | None = None,
              file_type: str = "stl") -> tuple[trimesh.Trimesh, m3d.Manifold]:
    """Carica e ripara una mesh da file o da bytes. Solleva MeshError se non è un solido valido."""
    import io
    try:
        if data is not None:
            mesh = trimesh.load(io.BytesIO(data), file_type=file_type, force="mesh")
        else:
            mesh = trimesh.load(str(path), force="mesh")
    except Exception as e:  # formato illeggibile
        raise MeshError(f"impossibile leggere il file: {e}") from e
    if not isinstance(mesh, trimesh.Trimesh) or len(mesh.faces) == 0:
        raise MeshError("il file non contiene una mesh")
    mesh.merge_vertices()
    mesh.update_faces(mesh.nondegenerate_faces())
    mesh.update_faces(mesh.unique_faces())
    mesh.remove_unreferenced_vertices()
    if not mesh.is_watertight:
        trimesh.repair.fill_holes(mesh)
    trimesh.repair.fix_normals(mesh)
    if mesh.volume < 0:
        mesh.invert()

    man = trimesh_to_manifold(mesh)
    if man.status() != m3d.Error.NoError:
        raise MeshError(
            f"la mesh non è un solido chiuso valido ({man.status().name}). "
            "Riparala prima (es. PrusaSlicer/Bambu Studio 'Ripara', Meshmixer, Netfabb) e riprova.")
    return mesh, man


# ----------------------------------------------------------------------------
# Geometria 2D
# ----------------------------------------------------------------------------
def rings_to_shapely(rings) -> shapely.Geometry:
    """Contorni (senza gerarchia) -> geometria con regola even-odd."""
    geom = Polygon()
    for ring in rings:
        ring = np.asarray(ring)
        if len(ring) < 3:
            continue
        p = Polygon(ring)
        if not p.is_valid:
            p = p.buffer(0)
        geom = geom.symmetric_difference(p)
    return geom.buffer(0)


def section(part: m3d.Manifold, to_local: np.ndarray, z: float) -> shapely.Geometry:
    local = part.transform(T34(to_local))
    return rings_to_shapely(local.slice(z).to_polygons())


def polygons_of(geom) -> list[Polygon]:
    if geom.is_empty:
        return []
    if isinstance(geom, Polygon):
        return [geom]
    if isinstance(geom, MultiPolygon):
        return list(geom.geoms)
    return [g for g in getattr(geom, "geoms", []) if isinstance(g, Polygon) and not g.is_empty]


def safe_region(part: m3d.Manifold, to_local: np.ndarray, sign: int, s: Settings) -> shapely.Geometry:
    """Zona della faccia di taglio in cui un foro ci sta con pareti e fondo adeguati.

    sign = -1 se la parte sta sotto il piano (locale z<0), +1 se sopra.
    """
    depth = s.hole_depth + s.floor
    zs = [EPS_SLICE, depth * 0.25, depth * 0.5, depth * 0.75, depth]
    region = None
    for z in zs:
        sec = section(part, to_local, sign * z)
        if sec.is_empty:
            return Polygon()
        er = sec.buffer(-s.keepout, join_style="mitre")
        region = er if region is None else region.intersection(er)
        if region.is_empty:
            return region
    return region


def place_pins(poly: Polygon, n: int, min_spacing: float) -> list[tuple[float, float]]:
    """Distribuisce n punti in un poligono (già eroso) il più lontano possibile."""
    if poly.is_empty or poly.area <= 0:
        return []
    if n == 1:
        p = polylabel(poly, tolerance=0.05) if poly.area > 0.01 else poly.representative_point()
        return [(p.x, p.y)]
    minx, miny, maxx, maxy = poly.bounds
    step = max(0.25, math.sqrt(poly.area) / 40)
    xs = np.arange(minx, maxx + step, step)
    ys = np.arange(miny, maxy + step, step)
    gx, gy = np.meshgrid(xs, ys)
    gx, gy = gx.ravel(), gy.ravel()
    inside = shapely.contains_xy(poly, gx, gy)
    pts = np.column_stack([gx[inside], gy[inside]])
    if len(pts) == 0:
        p = poly.representative_point()
        return [(p.x, p.y)]
    c = np.array(poly.centroid.coords[0])
    chosen = [pts[np.argmax(np.linalg.norm(pts - c, axis=1))]]
    dmin = np.linalg.norm(pts - chosen[0], axis=1)
    while len(chosen) < n:
        i = int(np.argmax(dmin))
        if dmin[i] < min_spacing:
            break
        chosen.append(pts[i])
        dmin = np.minimum(dmin, np.linalg.norm(pts - pts[i], axis=1))
    # rilassamento di Lloyd: distribuzione uniforme sulla superficie disponibile
    centers = np.array(chosen, dtype=float)
    for _ in range(30):
        owner = np.argmin(np.linalg.norm(pts[:, None, :] - centers[None, :, :], axis=2), axis=1)
        new = np.array([pts[owner == k].mean(axis=0) if np.any(owner == k) else centers[k]
                        for k in range(len(centers))])
        # riporta ogni centro sul punto ammissibile più vicino (zone non convesse)
        new = pts[np.argmin(np.linalg.norm(pts[:, None, :] - new[None, :, :], axis=2), axis=0)]
        if np.allclose(new, centers):
            break
        centers = new
    return [tuple(p) for p in centers]


# ----------------------------------------------------------------------------
# Solidi per pin e fori
# ----------------------------------------------------------------------------
def chamfered_cylinder(r: float, length: float, c: float, chamfer_bottom=True) -> m3d.Manifold:
    """Cilindro lungo Z da 0 a length, con smussi."""
    c = min(c, r * 0.4, length * 0.25)
    body = m3d.Manifold.cylinder(length, r, r, SEGMENTS)
    if c <= 0:
        return body
    z0 = c if chamfer_bottom else 0.0
    core = m3d.Manifold.cylinder(length - z0 - c, r, r, SEGMENTS).translate((0, 0, z0))
    inner = m3d.Manifold.cylinder(length, r - c, r - c, SEGMENTS)
    return m3d.Manifold.batch_hull([core, inner])


def hole_solid(s: Settings, two_sided: bool) -> m3d.Manifold:
    """Foro in coordinate locali: asse Z, imbocco svasato su z=0.
    two_sided=True: da -depth a +depth. Altrimenti solo da 0 a +depth."""
    r, d, c = s.hole_r, s.hole_depth, s.chamfer
    up = m3d.Manifold.cylinder(d, r, r, SEGMENTS)
    up = up + m3d.Manifold.cylinder(c, r + c, r, SEGMENTS)
    if not two_sided:
        # piccolo sovrapposizione sotto il piano per un taglio pulito
        return up + m3d.Manifold.cylinder(0.2, r + c, r + c, SEGMENTS).translate((0, 0, -0.2))
    down = m3d.Manifold.cylinder(d, r, r, SEGMENTS).translate((0, 0, -d))
    down = down + m3d.Manifold.cylinder(c, r, r + c, SEGMENTS).translate((0, 0, -c))
    return up + down


def male_pin_solid(s: Settings) -> m3d.Manifold:
    """Pin integrato: affonda 1 mm nella parte sotto (z<0) e sporge sopra."""
    protrusion = s.pin_len / 2
    pin = chamfered_cylinder(s.pin_d / 2, protrusion + 1.0, s.chamfer, chamfer_bottom=False)
    return pin.translate((0, 0, -1.0))


def loose_pin(s: Settings) -> m3d.Manifold:
    """Pin separato, da stampare sdraiato con un piccolo piano d'appoggio."""
    r = s.pin_d / 2
    pin = chamfered_cylinder(r, s.pin_len, s.chamfer)
    pin = pin.translate((0, 0, -s.pin_len / 2)).rotate((0, 90, 0))   # asse lungo X
    flat = min(0.4, r * 0.15)
    pin = pin.trim_by_plane((0, 0, 1), -r + flat)
    return pin.translate((0, 0, r - flat))


# ----------------------------------------------------------------------------
# Definizione dei tagli
# ----------------------------------------------------------------------------
AXES = {"x": 0, "y": 1, "z": 2}


def parse_coord(val: str, axis: int, bmin, bmax) -> float:
    val = val.strip()
    if val.endswith("%"):
        return bmin[axis] + (bmax[axis] - bmin[axis]) * float(val[:-1]) / 100.0
    return float(val)


def bed_cuts(bmin, bmax, bed, margin: float, s: Settings, skip_axes=()) -> list[tuple[int, float]]:
    """Tagli equidistanti (asse, coordinata) perché ogni parte stia nel volume di stampa."""
    extent = np.asarray(bmax) - np.asarray(bmin)
    usable = np.asarray(bed, dtype=float) - margin
    if s.mode == "integrated":
        usable = usable - s.pin_len / 2   # i pin sporgenti occupano spazio
    cuts = []
    for ax in range(3):
        if ax in skip_axes:
            continue
        n_parts = int(math.ceil(extent[ax] / max(usable[ax], 1.0) - 1e-9))
        for i in range(1, max(n_parts, 1)):
            cuts.append((ax, float(bmin[ax] + extent[ax] * i / n_parts)))
    return cuts


def build_planes(args, bmin, bmax, s: Settings) -> list[CutPlane]:
    planes: list[CutPlane] = []
    extent = bmax - bmin

    def add_axis(ax: int, coord: float, how: str):
        n = np.zeros(3)
        n[ax] = 1.0
        if not (bmin[ax] + 0.5 < coord < bmax[ax] - 0.5):
            print(f"  ! taglio {'XYZ'[ax]}={coord:.2f} fuori dal modello: ignorato")
            return
        planes.append(CutPlane(n, coord, f"{'XYZ'[ax]}={coord:.2f} ({how})"))

    for name, ax in AXES.items():
        for v in getattr(args, f"cut_{name}") or []:
            add_axis(ax, parse_coord(v, ax, bmin, bmax), "manuale")
        n_parts = getattr(args, f"split_{name}")
        if n_parts and n_parts > 1:
            for i in range(1, n_parts):
                add_axis(ax, bmin[ax] + extent[ax] * i / n_parts, f"{n_parts} parti uguali")

    if args.bed:
        skip = [ax for ax in range(3) if any(abs(p.normal[ax]) > 0.999 for p in planes)]
        for ax, coord in bed_cuts(bmin, bmax, args.bed, args.bed_margin, s, skip):
            add_axis(ax, coord, f"piatto {args.bed[ax]:.0f} mm")

    for i, pl in enumerate(args.plane or []):
        p = np.array(pl[:3], dtype=float)
        n = np.array(pl[3:], dtype=float)
        if np.linalg.norm(n) == 0:
            sys.exit("Errore: normale nulla in --plane")
        n = n / np.linalg.norm(n)
        planes.append(CutPlane(n, float(n @ p), f"piano libero #{i + 1}"))
    return planes


# ----------------------------------------------------------------------------
# Elaborazione
# ----------------------------------------------------------------------------
def split_all(man: m3d.Manifold, planes: list[CutPlane], min_volume: float, warnings: list) -> list[Part]:
    parts = [Part(man)]
    for pi, pl in enumerate(planes):
        new_parts = []
        hit = False
        for part in parts:
            if pl.bounded:
                cut = piece_cut if pl.mode == "piece" else box_cut
                pieces, did = cut(part.man, pl, warnings)
                hit = hit or did
            else:
                pieces = part.man.split_by_plane(tuple(pl.normal), pl.offset)
            for piece in pieces:
                if piece.is_empty():
                    continue
                for comp in piece.decompose():
                    if comp.volume() < min_volume:
                        warnings.append(f"scartato frammento minuscolo ({comp.volume():.2f} mm³) al taglio {pl.label}")
                        continue
                    new_parts.append(Part(comp))
        parts = new_parts
        if pl.bounded and not hit:
            warnings.append(f"taglio {pl.label}: il riquadro non intercetta materiale, nessun taglio eseguito")
        if pl.bounded and getattr(pl, "chosen", None):
            pl.label += " · stacca " + ", ".join(sorted(pl.chosen))

    # registra le facce di taglio effettivamente toccate da ogni parte
    for part in parts:
        part.faces = []
        verts = np.asarray(part.man.to_mesh().vert_properties)[:, :3]
        for pi, pl in enumerate(planes):
            if pl.bounded:
                # la parte può attraversare il piano fuori dal riquadro: guarda solo dentro
                rect, L = pl.rect_local(), pl.to_local()
                below = section(part.man, L, -EPS_SLICE).intersection(rect).area
                above = section(part.man, L, +EPS_SLICE).intersection(rect).area
                if below > 0.01 and above < 0.01:
                    part.faces.append(Face(pi, pl.normal.copy(), below))
                elif above > 0.01 and below < 0.01:
                    part.faces.append(Face(pi, -pl.normal, above))
                continue
            d = verts @ pl.normal - pl.offset
            if abs(d.max()) < TOUCH_TOL:
                sign, outward = -1, pl.normal
            elif abs(d.min()) < TOUCH_TOL:
                sign, outward = +1, -pl.normal
            else:
                continue
            area = section(part.man, pl.to_local(), sign * EPS_SLICE).area
            if area > 0.01:
                part.faces.append(Face(pi, outward.copy(), area))
    return parts


def side_name(pl: CutPlane, side: int) -> str:
    ax = int(np.argmax(np.abs(pl.normal)))
    sign = side * np.sign(pl.normal[ax])
    return f"lato {'+' if sign > 0 else '−'}{'XYZ'[ax]}"


def wall_area(inside: m3d.Manifold, pl: CutPlane) -> float:
    """Superficie del pezzo staccato che giace sulle pareti laterali/di fondo del riquadro."""
    if inside.is_empty() or inside.volume() < 1e-6:
        return 0.0
    tm = manifold_to_trimesh(inside)
    F = pl.frame()
    loc = (tm.triangles_center - F[:3, 3]) @ F[:3, :3]
    tol = 1e-3
    on_wall = ((np.abs(np.abs(loc[:, 0]) - pl.w / 2) < tol) | (np.abs(np.abs(loc[:, 1]) - pl.h / 2) < tol)
               | (np.abs(np.abs(loc[:, 2]) - pl.depth) < tol))
    return float(tm.area_faces[on_wall].sum())


def box_cut(man: m3d.Manifold, pl: CutPlane, warnings: list):
    """Stacca solo il materiale dentro il parallelepipedo del riquadro."""
    best = None
    for side in ((1, -1) if pl.side == 0 else (pl.side,)):
        inside = man ^ pl.region(side)
        if inside.is_empty() or inside.volume() < 1e-6:
            continue
        score = (round(wall_area(inside, pl)), inside.volume())
        if best is None or score < best[0]:
            best = (score, side, inside)
    if best is None:
        return [man], False
    (walls, _), side, inside = best
    if walls > 0.5:
        warnings.append(f"taglio {pl.label}: il riquadro taglia anche materiale sui bordi "
                        f"({walls:.0f} mm²) — ingrandiscilo o spostalo se non era voluto")
    pl.chosen = getattr(pl, "chosen", set()) | {side_name(pl, side)}
    return [inside, man - pl.region(side)], True


def piece_cut(man: m3d.Manifold, pl: CutPlane, warnings: list):
    """Taglia col piano solo dentro il riquadro: si staccano i pezzi che attraversano
    il riquadro dal lato scelto, il resto viene lasciato unito."""
    pos, neg = man.split_by_plane(tuple(pl.normal), pl.offset)
    L, rect = pl.to_local(), pl.rect_local()
    info = {}
    for side, piece in ((1, pos), (-1, neg)):
        touching, others, outside, vol = [], [], 0.0, 0.0
        for comp in ([] if piece.is_empty() else piece.decompose()):
            sec = section(comp, L, side * EPS_SLICE)
            if sec.intersection(rect).area > 0.5:
                touching.append(comp)
                outside += sec.difference(rect).area
                vol += comp.volume()
            else:
                others.append(comp)
        info[side] = (touching, others, outside, vol)
    sides = [sd for sd in (1, -1) if info[sd][0]]
    if pl.side != 0:
        sides = [sd for sd in sides if sd == pl.side]
    if not sides:
        return [man], False
    # automatico: il lato i cui pezzi stanno tutti dentro il riquadro; a pari merito il più piccolo
    side = min(sides, key=lambda sd: (round(info[sd][2]), info[sd][3]))
    touching, others, outside, _ = info[side]
    rest = [neg if side > 0 else pos] + others
    rest = m3d.Manifold.batch_boolean(rest, m3d.OpType.Add) if len(rest) > 1 else rest[0]
    if outside > 1.0:
        warnings.append(f"taglio {pl.label}: il pezzo staccato attraversa il piano anche fuori dal riquadro "
                        f"({outside:.0f} mm²) e lì viene tagliato comunque — allarga il riquadro o cambia lato")
    pl.chosen = getattr(pl, "chosen", set()) | {side_name(pl, side)}
    return touching + [rest], True


def add_pins(parts: list[Part], planes: list[CutPlane], s: Settings, warnings: list) -> list[dict]:
    joints = []
    if s.mode == "none":
        return joints
    for pi, pl in enumerate(planes):
        to_local = pl.to_local()
        from_local = np.linalg.inv(to_local)
        below = [i for i, p in enumerate(parts) for f in p.faces
                 if f.plane_idx == pi and f.outward @ pl.normal > 0]
        above = [i for i, p in enumerate(parts) for f in p.faces
                 if f.plane_idx == pi and f.outward @ pl.normal < 0]
        if not below or not above:
            continue
        # sezioni a filo (per accoppiare le parti) e zone sicure
        flush = {i: section(parts[i].man, to_local, -EPS_SLICE) for i in below}
        flush.update({i: section(parts[i].man, to_local, +EPS_SLICE) for i in above})
        safe = {i: safe_region(parts[i].man, to_local, -1, s) for i in below}
        safe.update({i: safe_region(parts[i].man, to_local, +1, s) for i in above})

        for a in below:
            for b in above:
                contact = flush[a].intersection(flush[b])
                if pl.bounded:
                    contact = contact.intersection(pl.rect_local())
                if contact.is_empty or contact.area < 1.0:
                    continue
                region = safe[a].intersection(safe[b])
                regions_contact = polygons_of(contact)
                pins_here = []
                for cpoly in regions_contact:
                    if cpoly.area < 1.0:
                        continue
                    sub = region.intersection(cpoly)
                    subpolys = [p for p in polygons_of(sub) if p.area > 1e-6]
                    if not subpolys:
                        warnings.append(
                            f"taglio {pl.label}: zona di contatto di {cpoly.area:.0f} mm² troppo sottile "
                            f"per un pin Ø{s.pin_d} (prova --pin-d più piccolo o --wall minore)")
                        continue
                    if s.pins_per_face:
                        n = s.pins_per_face
                    else:
                        n = 1 + int(cpoly.area // s.area_per_pin)
                        # almeno 2 pin (se ci stanno) per impedire la rotazione
                        n = max(1, min(s.max_pins, max(n, 2)))
                    # distribuisce i pin sui sotto-poligoni sicuri, il più grande prima
                    subpolys.sort(key=lambda p: p.area, reverse=True)
                    total = sum(p.area for p in subpolys)
                    remaining = n
                    for k, sp in enumerate(subpolys):
                        if remaining <= 0:
                            break
                        share = remaining if k == len(subpolys) - 1 else max(1, round(n * sp.area / total))
                        share = min(share, remaining)
                        pts = place_pins(sp, share, min_spacing=2 * s.keepout)
                        pins_here.extend(pts)
                        remaining -= len(pts)
                if not pins_here:
                    continue
                # applica fori / pin
                for (x, y) in pins_here:
                    M = from_local @ trimesh.transformations.translation_matrix([x, y, 0])
                    if s.mode == "separate":
                        hole = hole_solid(s, two_sided=True).transform(T34(M))
                        parts[a].man = parts[a].man - hole
                        parts[b].man = parts[b].man - hole
                    else:  # integrated: pin sulla parte sotto, foro su quella sopra
                        hole = hole_solid(s, two_sided=False).transform(T34(M))
                        pin = male_pin_solid(s).transform(T34(M))
                        parts[b].man = parts[b].man - hole
                        parts[a].man = parts[a].man + pin
                if s.mode == "integrated":
                    for f in parts[a].faces:
                        if f.plane_idx == pi:
                            f.male = True
                joints.append({"plane": pl.label, "a": a, "b": b, "pins": len(pins_here)})
    return joints


def orient_for_print(part: Part) -> np.ndarray:
    """Ruota la parte per appoggiare sul piatto la faccia di taglio più grande (senza pin sporgenti)."""
    candidates = [f for f in part.faces if not f.male]
    if not candidates:
        return np.eye(4)
    f = max(candidates, key=lambda f: f.area)
    return trimesh.geometry.align_vectors(f.outward, [0, 0, -1])


def process(man: m3d.Manifold, bounds, planes: list[CutPlane], s: Settings, out: Path,
            orient: bool = False, bed=None, explode: float = 0.35, min_volume: float = 1.0,
            input_name: str = "", log=lambda *a: None, preview_glb: Path | None = None) -> dict:
    """Esegue tagli + pin, scrive i file in `out` e restituisce il report."""
    bmin, bmax = np.asarray(bounds[0]), np.asarray(bounds[1])
    out = Path(out)
    warnings: list[str] = []
    parts = split_all(man, planes, min_volume, warnings)
    log(f"Parti ottenute: {len(parts)}")
    joints = add_pins(parts, planes, s, warnings)

    out.mkdir(parents=True, exist_ok=True)
    for old in list(out.glob("*.stl")) + list(out.glob("*.glb")):
        old.unlink()

    width = max(2, len(str(len(parts))))
    report = {"input": input_name, "settings": vars(s) | {"hole_d": 2 * s.hole_r}, "parts": [], "joints": [], "warnings": warnings}
    scene = trimesh.Scene()
    flat_scene = trimesh.Scene() if preview_glb else None
    center = (bmin + bmax) / 2
    palette = [[230, 97, 63], [66, 135, 245], [76, 175, 80], [255, 193, 7], [156, 39, 176],
               [0, 188, 212], [255, 87, 34], [121, 85, 72], [96, 125, 139], [233, 30, 99]]

    for i, part in enumerate(parts):
        part.name = f"parte_{i + 1:0{width}d}"
        if part.man.status() != m3d.Error.NoError:
            warnings.append(f"{part.name}: errore geometrico {part.man.status().name}")
        tm = manifold_to_trimesh(part.man)

        color = palette[i % len(palette)] + [255]
        if flat_scene is not None:
            flat = tm.copy()
            flat.visual.face_colors = color
            flat_scene.add_geometry(flat, node_name=part.name)
        # anteprima esplosa (orientamento originale)
        prev = tm.copy()
        prev.apply_translation((prev.bounds.mean(axis=0) - center) * explode)
        prev.visual.face_colors = color
        scene.add_geometry(prev, node_name=part.name)

        if orient:
            tm.apply_transform(orient_for_print(part))
        tm.apply_translation(-tm.bounds[0] * [0, 0, 1])   # appoggia su z=0
        tm.export(out / f"{part.name}.stl")
        e = tm.extents
        fits = None
        if bed is not None:
            bv = np.asarray(bed, dtype=float)
            fits = bool(np.all(np.sort(e[:2]) <= np.sort(bv[:2]) + 1e-6) and e[2] <= bv[2] + 1e-6)
            if not fits:
                warnings.append(f"{part.name}: {e[0]:.0f}x{e[1]:.0f}x{e[2]:.0f} mm non sta nel piatto così orientata")
        report["parts"].append({"file": f"{part.name}.stl", "size_mm": [round(v, 1) for v in e],
                                "volume_cm3": round(part.man.volume() / 1000, 2),
                                "watertight": bool(tm.is_watertight), "fits_bed": fits})

    total_pins = 0
    for j in joints:
        total_pins += j["pins"]
        report["joints"].append({"piano": j["plane"], "parte_A": parts[j["a"]].name,
                                 "parte_B": parts[j["b"]].name, "pin": j["pins"]})

    if s.mode == "separate" and total_pins:
        pin = loose_pin(s)
        manifold_to_trimesh(pin).export(out / "pin_singolo.stl")
        # tutti i pin necessari (+10% di scorta) disposti in griglia
        n_print = total_pins + max(1, math.ceil(total_pins * 0.1))
        cols = int(math.ceil(math.sqrt(n_print)))
        dx, dy = s.pin_len + 3, s.pin_d + 3
        allpins = m3d.Manifold.batch_boolean(
            [pin.translate((k % cols * dx, k // cols * dy, 0)) for k in range(n_print)], m3d.OpType.Add)
        manifold_to_trimesh(allpins).export(out / f"pin_tutti_x{n_print}.stl")
        report["pins_to_print"] = n_print

    report["total_pins"] = total_pins
    report["out_dir"] = str(out.resolve())
    report["planes"] = [pl.label for pl in planes]
    scene.export(out / "anteprima_esplosa.glb")
    if flat_scene is not None:
        flat_scene.export(preview_glb)
    (out / "report.json").write_text(json.dumps(report, indent=2, ensure_ascii=False, default=str))

    return report


# ----------------------------------------------------------------------------
# Main
# ----------------------------------------------------------------------------
def main(argv=None):
    ap = argparse.ArgumentParser(
        description="Scompone un STL in parti stampabili con pin di giunzione.",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    ap.add_argument("input", type=Path, help="file STL (o OBJ/3MF/PLY) di ingresso")
    ap.add_argument("-o", "--out", type=Path, help="cartella di uscita (default: <nome>_parti)")
    ap.add_argument("--info", action="store_true", help="mostra solo le dimensioni del modello ed esce")

    g = ap.add_argument_group("tagli (coordinate in mm, oppure in %% dell'ingombro, es. 50%%)")
    for a in "xyz":
        g.add_argument(f"--cut-{a}", nargs="+", metavar="POS", help=f"posizioni dei tagli perpendicolari all'asse {a.upper()}")
        g.add_argument(f"--split-{a}", type=int, metavar="N", help=f"divide in N parti uguali lungo {a.upper()}")
    g.add_argument("--bed", nargs=3, type=float, metavar=("X", "Y", "Z"),
                   help="volume di stampa: aggiunge i tagli necessari perché ogni parte ci stia")
    g.add_argument("--bed-margin", type=float, default=5.0, help="margine di sicurezza sul piatto (mm)")
    g.add_argument("--plane", nargs=6, type=float, action="append", metavar=("PX", "PY", "PZ", "NX", "NY", "NZ"),
                   help="piano di taglio arbitrario: un punto e la normale (ripetibile)")

    p = ap.add_argument_group("pin di giunzione")
    p.add_argument("--pins", choices=["separate", "integrated", "none"], default="separate",
                   help="separate: fori su entrambe le parti + pin da stampare a parte; "
                        "integrated: pin sporgente su una parte e foro sull'altra; none: nessun pin")
    p.add_argument("--pin-d", type=float, default=5.0, help="diametro del pin (mm)")
    p.add_argument("--pin-len", type=float, default=12.0, help="lunghezza totale del pin (mm)")
    p.add_argument("--clearance", type=float, default=0.15, help="gioco radiale tra pin e foro (mm)")
    p.add_argument("--wall", type=float, default=1.6, help="spessore minimo di parete attorno ai fori (mm)")
    p.add_argument("--max-pins", type=int, default=4, help="numero massimo di pin per zona di contatto")
    p.add_argument("--pins-per-face", type=int, help="numero fisso di pin per zona di contatto (salta l'automatico)")
    p.add_argument("--area-per-pin", type=float, default=1500.0, help="mm² di contatto per ogni pin aggiuntivo")

    o = ap.add_argument_group("uscita")
    o.add_argument("--orient", action="store_true",
                   help="ruota ogni parte con la faccia di taglio più grande appoggiata sul piatto")
    o.add_argument("--min-volume", type=float, default=1.0, help="scarta frammenti più piccoli (mm³)")
    o.add_argument("--explode", type=float, default=0.35, help="fattore di esplosione per l'anteprima GLB")
    args = ap.parse_args(argv)

    s = Settings(mode=args.pins, pin_d=args.pin_d, pin_len=args.pin_len, clearance=args.clearance,
                 wall=args.wall, max_pins=args.max_pins, pins_per_face=args.pins_per_face,
                 area_per_pin=args.area_per_pin)

    if not args.input.exists():
        sys.exit(f"Errore: file non trovato: {args.input}")
    try:
        mesh, man = load_mesh(args.input)
    except MeshError as e:
        sys.exit(f"Errore: {e}")
    bmin, bmax = mesh.bounds
    ext = bmax - bmin
    print(f"Modello: {args.input.name}")
    print(f"  ingombro: {ext[0]:.1f} x {ext[1]:.1f} x {ext[2]:.1f} mm   volume: {man.volume() / 1000:.1f} cm³")
    print(f"  X [{bmin[0]:.1f} .. {bmax[0]:.1f}]  Y [{bmin[1]:.1f} .. {bmax[1]:.1f}]  Z [{bmin[2]:.1f} .. {bmax[2]:.1f}]")
    if args.info:
        return 0

    planes = build_planes(args, bmin, bmax, s)
    if not planes and args.bed:
        print("Il modello sta già nel volume di stampa indicato: nessun taglio necessario.")
        return 0
    if not planes:
        sys.exit("Nessun taglio richiesto: usa --bed, --cut-x/y/z, --split-x/y/z o --plane (vedi --help).")
    print(f"Tagli ({len(planes)}):")
    for pl in planes:
        print(f"  - {pl.label}")

    report = process(man, mesh.bounds, planes, s, out=args.out or args.input.with_name(args.input.stem + "_parti"),
                     orient=args.orient, bed=args.bed, explode=args.explode, min_volume=args.min_volume,
                     input_name=str(args.input), log=print)
    out = Path(report["out_dir"])
    warnings = report["warnings"]
    total_pins = report["total_pins"]
    joints = report["joints"]

    print()
    for pr in report["parts"]:
        sz = pr["size_mm"]
        flag = "" if pr["fits_bed"] in (None, True) else "  <-- NON sta nel piatto"
        print(f"  {pr['file']:<16} {sz[0]:7.1f} x {sz[1]:7.1f} x {sz[2]:7.1f} mm  {pr['volume_cm3']:8.2f} cm³{flag}")
    if joints:
        print("\nGiunzioni:")
        for j in report["joints"]:
            print(f"  {j['parte_A']} <-> {j['parte_B']}   ({j['piano']}, {j['pin']} pin)")
    if s.mode == "separate" and total_pins:
        print(f"\nPin: {total_pins} necessari, Ø{s.pin_d} x {s.pin_len} mm, fori Ø{2 * s.hole_r:.2f} mm"
              f" -> stampa pin_tutti_x{report['pins_to_print']}.stl")
    elif s.mode == "integrated" and total_pins:
        print(f"\nPin integrati: {total_pins} (Ø{s.pin_d} mm, sporgenza {s.pin_len / 2:.1f} mm, fori Ø{2 * s.hole_r:.2f} mm)")
    if warnings:
        print("\nAvvisi:")
        for w in warnings:
            print(f"  ! {w}")
    print(f"\nFile salvati in: {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
