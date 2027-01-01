"""Cut garments from a body and drape them on a pose with Blender's cloth."""

from dataclasses import dataclass

import bmesh
import bpy
import numpy as np
from mathutils import Vector
from mathutils.bvhtree import BVHTree

from .makehuman import Rig
from .mesh import vertex_normals

FRAMES = 26  # Enough for folds to settle at 24 frames per second.


@dataclass
class Cloth:
    """A garment in the rest pose: quads, skin weights and pinned vertices."""

    points: np.ndarray
    faces: list
    weights: np.ndarray
    pinned: np.ndarray


def mesh_object(
    name: str, points: np.ndarray, faces: list | np.ndarray
) -> bpy.types.Object:
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(
        [tuple(map(float, p)) for p in points],
        [],
        [list(dict.fromkeys(map(int, f))) for f in faces],
    )
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    return obj


def cut(
    points: np.ndarray,
    faces: np.ndarray,
    planes: list,
    levels: int,
    parts: list | None = None,
) -> tuple[np.ndarray, list]:
    """Keep the part behind every (point, normal) plane and subdivide it.

    A plane in ``parts`` cuts only the vertices of its mask.
    """
    used, inverse = np.unique(faces, return_inverse=True)
    obj = mesh_object("cut", points[used], inverse.reshape(faces.shape))
    mesh = obj.data
    work = bmesh.new()
    work.from_mesh(mesh)
    work.verts.ensure_lookup_table()
    groups = [(None, *p) for p in planes]
    for mask, point, normal in parts or []:
        chosen = {work.verts[i] for i in np.flatnonzero(mask[used])}
        edges = [e for e in work.edges if chosen.issuperset(e.verts)]
        inner = [f for f in work.faces if chosen.issuperset(f.verts)]
        groups.insert(0, ([*chosen, *edges, *inner], point, normal))
    for geometry, point, normal in groups:
        if geometry is None:
            geometry = [*work.verts, *work.edges, *work.faces]
        bmesh.ops.bisect_plane(
            work,
            geom=[g for g in geometry if g.is_valid],
            dist=1e-4,
            plane_co=Vector(point),
            plane_no=Vector(normal),
            clear_outer=True,
        )
    bmesh.ops.remove_doubles(work, verts=work.verts, dist=0.002)
    loose = [v for v in work.verts if not v.link_faces]
    bmesh.ops.delete(work, geom=loose, context="VERTS")
    work.to_mesh(mesh)
    work.free()
    if levels:
        modifier = obj.modifiers.new("fine", "SUBSURF")
        modifier.levels = modifier.render_levels = levels
        modifier.boundary_smooth = "PRESERVE_CORNERS"
    result = read(obj)
    bpy.data.objects.remove(obj)
    return result


def read(obj: bpy.types.Object) -> tuple[np.ndarray, list]:
    """Evaluated vertices and faces."""
    graph = bpy.context.evaluated_depsgraph_get()
    mesh = obj.evaluated_get(graph).data
    points = np.empty(len(mesh.vertices) * 3, np.float32)
    mesh.vertices.foreach_get("co", points)
    return points.reshape(-1, 3).astype(float), [
        tuple(p.vertices) for p in mesh.polygons
    ]


def transfer(
    points: np.ndarray,
    source: np.ndarray,
    faces: np.ndarray,
    weights: np.ndarray,
) -> np.ndarray:
    """Skin weights at the closest point of the source surface."""
    triangles = np.concatenate([faces[:, [0, 1, 2]], faces[:, [0, 2, 3]]])
    tree = BVHTree.FromPolygons(
        [tuple(p) for p in source], [tuple(map(int, t)) for t in triangles]
    )
    result = np.empty((len(points), weights.shape[1]), np.float32)
    for i, point in enumerate(points):
        near, _, face, _ = tree.find_nearest(Vector(point))
        corners = triangles[face]
        a, b, c = source[corners]
        basis = np.stack((b - a, c - a), axis=1)
        u, v = np.linalg.lstsq(basis, np.array(near) - a, rcond=None)[0]
        share = np.clip([1 - u - v, u, v], 0, 1)
        result[i] = share @ weights[corners]
    return result / result.sum(axis=1, keepdims=True)


@dataclass
class Fabric:
    mass: float
    tension: float
    bending: float


def push_out(
    points: np.ndarray, tree: BVHTree, clearance: float, reach: float = 0.06
) -> np.ndarray:
    """Move vertices that ended below a surface back outside it."""
    result = points.copy()
    for i, point in enumerate(points):
        near, normal, _, distance = tree.find_nearest(Vector(point))
        if near is None or distance > reach:
            continue
        depth = (Vector(point) - near).dot(normal)
        if abs(depth) < 0.5 * distance and distance > clearance:
            continue  # Beside an open edge, such as above a waistband.
        if depth < clearance:
            result[i] = near + normal * clearance
    return result


def surface(points: np.ndarray, faces: np.ndarray | list) -> BVHTree:
    return BVHTree.FromPolygons(
        [tuple(map(float, p)) for p in points],
        [tuple(dict.fromkeys(map(int, f))) for f in faces],
    )


def drape(
    cloth: Cloth,
    rig: Rig,
    colliders: list[tuple[np.ndarray, np.ndarray | list]],
    fabric: Fabric,
) -> np.ndarray:
    """Vertices of the garment after it settled on the posed body.

    The cloth starts where skinning puts it and keeps the edge lengths of its
    rest pose, so bent joints fold the surplus instead of tearing through.
    """
    scene = bpy.context.scene
    scene.frame_start, scene.frame_end = 1, FRAMES
    start = rig.skin(cloth.points, cloth.weights)
    trees = [surface(points, faces) for points, faces in colliders]
    for tree in trees:
        start = push_out(start, tree, 0.007)
    objects = []
    for points, faces in colliders:
        body = mesh_object("collider", points, faces)
        body.modifiers.new("Collision", "COLLISION")
        body.collision.thickness_outer = 0.003
        body.collision.thickness_inner = 0.03
        body.collision.cloth_friction = 12
        objects.append(body)
    garment = mesh_object("garment", cloth.points, cloth.faces)
    basis = garment.shape_key_add(name="Basis")
    posed = garment.shape_key_add(name="posed")
    posed.data.foreach_set("co", start.astype(np.float32).ravel())
    posed.value = 1
    group = garment.vertex_groups.new(name="pin")
    for index in np.flatnonzero(cloth.pinned > 0):
        group.add([int(index)], float(cloth.pinned[index]), "REPLACE")
    modifier = garment.modifiers.new("Cloth", "CLOTH")
    settings = modifier.settings
    settings.rest_shape_key = basis
    settings.quality = 6
    settings.mass = fabric.mass
    settings.air_damping = 1.0
    settings.tension_stiffness = fabric.tension
    settings.compression_stiffness = fabric.tension
    settings.shear_stiffness = fabric.tension / 3
    settings.bending_stiffness = fabric.bending
    settings.tension_damping = settings.compression_damping = 10
    settings.bending_damping = 0.6
    settings.shrink_min = 0.0
    settings.vertex_group_mass = "pin"
    settings.pin_stiffness = 5
    collision = modifier.collision_settings
    collision.collision_quality = 3
    collision.distance_min = 0.003
    collision.use_self_collision = True
    collision.self_distance_min = 0.002
    modifier.point_cache.frame_start = 1
    modifier.point_cache.frame_end = FRAMES
    for frame in range(1, FRAMES + 1):
        scene.frame_set(frame)
    points, _ = read(garment)
    for tree in trees:
        points = push_out(points, tree, 0.004)
    for obj in (*objects, garment):
        mesh = obj.data
        bpy.data.objects.remove(obj)
        bpy.data.meshes.remove(mesh)
    return points


class Neighbours:
    """Reuse the same edge order and vertex degrees on every smoothing pass."""

    def __init__(self, faces: list, count: int) -> None:
        edges: dict[tuple, list] = {}
        for face in faces:
            for a, b in zip(face, (*face[1:], face[0]), strict=True):
                key = (min(a, b), max(a, b))
                edges.setdefault(key, []).append((a, b))
        # Fold open edges in face order, retaining the winding.
        self.boundary = [e[0] for e in edges.values() if len(e) == 1]
        pairs = np.array(sorted(edges))
        self.first, self.second = np.vstack((pairs, pairs[:, ::-1])).T
        degree = np.bincount(self.first, minlength=count)
        self.degree = np.maximum(degree, 1)[:, None]

    def delta(self, points: np.ndarray) -> np.ndarray:
        mean = np.zeros_like(points)
        np.add.at(mean, self.first, points[self.second])
        return mean / self.degree - points


def relax(points: np.ndarray, faces: list, rounds: int = 2) -> np.ndarray:
    """Remove solver noise without shrinking the folds (Taubin smoothing)."""
    neighbours = Neighbours(faces, len(points))
    for _ in range(rounds):
        for factor in (0.5, -0.52):
            points = points + factor * neighbours.delta(points)
    return points


def soften(
    points: np.ndarray, faces: list, share: np.ndarray, rounds: int
) -> np.ndarray:
    """Average every vertex with its neighbours, scaled by its share."""
    neighbours = Neighbours(faces, len(points))
    for _ in range(rounds):
        points = points + 0.5 * share[:, None] * neighbours.delta(points)
    return points


def press_hems(points: np.ndarray, faces: list) -> np.ndarray:
    """Straighten five rows next to each seam."""
    neighbours = Neighbours(faces, len(points))
    border = np.sort(neighbours.boundary, axis=1)
    rim = np.unique(border)
    share = np.zeros(len(points))
    share[rim] = 1
    for _ in range(5):
        np.maximum.at(share, neighbours.first, share[neighbours.second] - 0.2)
    # The edge follows itself, so that it neither frays nor shrinks away.
    a, b = np.vstack((border, border[:, ::-1])).T
    degree = np.bincount(a)[rim, None]
    for _ in range(14):
        edge = np.zeros_like(points)
        np.add.at(edge, a, points[b])
        smooth = points + 0.5 * share[:, None] * neighbours.delta(points)
        smooth[rim] = 0.5 * points[rim] + 0.5 * edge[rim] / degree
        points = smooth
    return points


def lip(points: np.ndarray, faces: list) -> tuple[np.ndarray, list, np.ndarray]:
    """Turn every open edge inwards, so that hems look like folded cloth.

    Also returns the original vertex of every vertex, for its texture.
    """
    depth, thick = 0.018, 0.0035
    neighbours = Neighbours(faces, len(points))
    border = neighbours.boundary
    rim = np.unique(border)
    normals = vertex_normals(points, faces, 1e-12)
    first, second = neighbours.first, neighbours.second
    inward = np.zeros_like(points)
    on_rim = np.zeros(len(points), bool)
    on_rim[rim] = True
    use = on_rim[first] & ~on_rim[second]
    np.add.at(inward, first[use], points[second[use]] - points[first[use]])
    inward /= np.maximum(np.linalg.norm(inward, axis=1), 1e-9)[:, None]
    count = len(points)
    index = np.full(count, -1)
    index[rim] = np.arange(len(rim))
    ring = points[rim] - normals[rim] * thick
    inside = ring + inward[rim] * depth - normals[rim] * thick * 0.5
    extra = []
    for a, b in border:
        i, j = count + index[a], count + index[b]
        extra.append((b, a, i, j))
        extra.append((j, i, i + len(rim), j + len(rim)))
    return (
        np.concatenate((points, ring, inside)),
        [*faces, *(tuple(map(int, f)) for f in extra)],
        np.concatenate((np.arange(count), rim, rim)),
    )
