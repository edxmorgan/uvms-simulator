"""Validated collision assets shared by obstacle producers and consumers."""
from functools import lru_cache
from dataclasses import dataclass
from pathlib import Path

import fcl
import numpy as np
import trimesh
from scipy.spatial.transform import Rotation
from ament_index_python.packages import get_package_share_directory


def upper_sum(values):
    """Outward sum of nonnegative operands, retaining an exact zero."""
    total = 0.
    for value in values:
        value = float(value)
        if np.isnan(value) or value < 0:
            raise ValueError('Collision enclosure has a negative or NaN term')
        if value:
            total = float(np.nextafter(total+value, np.inf))
    return total


def upper_product(first, second):
    first, second = float(first), float(second)
    if np.isnan(first) or np.isnan(second) or min(first, second) < 0:
        raise ValueError('Collision enclosure has a negative or NaN factor')
    if first == 0 or second == 0:
        return 0.
    return float(np.nextafter(first*second, np.inf))


def upper_norm(values):
    """Outward Euclidean bound, using directed rounding after each operation."""
    values = np.abs(np.asarray(values, dtype=float))
    with np.errstate(over='ignore', under='ignore', invalid='ignore'):
        squares = np.where(values == 0, 0., np.nextafter(values*values, np.inf))
        total = squares[..., 0]
        for index in range(1, values.shape[-1]):
            addition = total+squares[..., index]
            total = np.where(addition == 0, 0., np.nextafter(addition, np.inf))
        return np.where(total == 0, 0., np.nextafter(np.sqrt(total), np.inf))


def enclosing_sphere(bounds):
    """Enclose the supplied boxes, including midpoint/subtraction roundoff."""
    bounds = np.asarray(bounds, dtype=float)
    center = bounds[..., 0, :]*.5+bounds[..., 1, :]*.5
    extent = np.maximum(np.nextafter(center-bounds[..., 0, :], np.inf),
                        np.nextafter(bounds[..., 1, :]-center, np.inf))
    return center, upper_norm(extent)


def transformed_bounds(bounds, rotation, translation):
    """Enclose transformed boxes with outward-rounded interval arithmetic.

    All inputs are represented float64 geometry/transform values. Broadcasting
    permits one bounded batch for all robot links; no geometric epsilon is used.
    """
    bounds, rotation, translation = map(np.asarray, (bounds, rotation, translation))
    low_product = rotation*bounds[..., None, 0, :]
    high_product = rotation*bounds[..., None, 1, :]
    lower = np.nextafter(np.minimum(low_product, high_product), -np.inf)
    upper = np.nextafter(np.maximum(low_product, high_product), np.inf)
    lo, hi = lower[..., 0], upper[..., 0]
    for index in (1, 2):
        lo = np.nextafter(lo+lower[..., index], -np.inf)
        hi = np.nextafter(hi+upper[..., index], np.inf)
    return np.stack((np.nextafter(lo+translation, -np.inf),
                     np.nextafter(hi+translation, np.inf)), axis=-2)


def box_distance_lower(first_lower, first_upper, second_lower, second_upper):
    """A downward-rounded separation bound; uncertain pairs remain candidates."""
    separation = np.maximum(np.maximum(
        np.nextafter(first_lower-second_upper, -np.inf),
        np.nextafter(second_lower-first_upper, -np.inf)), 0.)
    with np.errstate(over='ignore', under='ignore'):
        squares = np.maximum(np.nextafter(separation*separation, -np.inf), 0.)
        total = squares[..., 0]
        for index in (1, 2):
            total = np.maximum(np.nextafter(total+squares[..., index], -np.inf), 0.)
        return np.maximum(np.nextafter(np.sqrt(total), -np.inf), 0.)


@dataclass(frozen=True)
class CollisionMeshAsset:
    """One canonical local-frame surface and its immutable query geometry."""
    geometry: object
    vertices: np.ndarray
    faces: np.ndarray
    bounds: np.ndarray
    radius: float


def collision_mesh_asset(resource, scale, rpy=(0., 0., 0.), xyz=(0., 0., 0.)):
    resource = str(resolve_collision_mesh(str(resource)).resolve())
    return _collision_mesh_asset(resource, tuple(scale), tuple(rpy), tuple(xyz))


@lru_cache(maxsize=128)
def _collision_mesh_asset(resource, scale, rpy, xyz):
    """Prepare a scaled/origin-transformed mesh once for every consumer."""
    if (len(rpy) != 3 or len(xyz) != 3
            or not np.isfinite(np.r_[rpy, xyz]).all()):
        raise ValueError('Collision mesh origin requires finite XYZ and RPY triples')
    mesh = collision_surface_mesh(4, (), resource, scale)
    vertices = np.array(mesh.vertices, dtype=np.float64, copy=True)
    faces = np.array(mesh.faces, dtype=np.int32, copy=True)
    if any(rpy) or any(xyz):
        vertices = vertices@Rotation.from_euler('xyz', rpy).as_matrix().T+xyz
    if not np.isfinite(vertices).all():
        raise ValueError('Collision mesh origin produced nonfinite vertices')
    bounds = np.array([vertices.min(axis=0), vertices.max(axis=0)])
    geometry = fcl.BVHModel()
    geometry.beginModel(len(vertices), len(faces))
    geometry.addSubModel(vertices, faces)
    geometry.endModel()
    radius = float(upper_norm(np.max(np.abs(bounds), axis=0)))
    for value in (vertices, faces, bounds):
        value.setflags(write=False)
    return CollisionMeshAsset(geometry, vertices, faces, bounds, radius)


def resolve_collision_mesh(resource):
    if resource.startswith("package://"):
        package, separator, relative = resource[10:].partition("/")
        if not separator:
            raise ValueError("package mesh URI must include a file path")
        try:
            path = Path(get_package_share_directory(package)) / relative
        except Exception as exc:
            raise ValueError(f"cannot resolve collision mesh package: {package}") from exc
    else:
        path = Path(resource.removeprefix("file://"))
        if not resource or not path.is_absolute():
            raise ValueError("collision mesh requires a package://, file:// or absolute path")
    if not path.is_file():
        raise ValueError(f"collision mesh does not exist: {resource}")
    return path


@lru_cache(maxsize=128)
def collision_geometry(kind, dimensions, resource="", scale=()):
    """Return (FCL geometry, enclosing radius about the obstacle origin).

    Geometry is immutable and cached; each consumer owns its collision objects.
    Meshes use triangle-surface semantics, just like the bathymetry.
    """
    dimensions = tuple(dimensions)
    required = {1: 1, 2: 3, 3: 2}
    if kind in required:
        if len(dimensions) != required[kind] or not np.all(np.isfinite(dimensions)) or min(dimensions) <= 0:
            raise ValueError(f"invalid dimensions for collision geometry {kind}: {dimensions}")
        if kind == 1:
            return fcl.Sphere(dimensions[0]), dimensions[0]
        if kind == 2:
            return fcl.Box(*dimensions), float(upper_norm(np.nextafter(np.asarray(dimensions)*.5, np.inf)))
        return fcl.Cylinder(*dimensions), float(upper_norm([dimensions[0], np.nextafter(dimensions[1]*.5, np.inf)]))
    if kind != 4:
        raise ValueError(f"unsupported collision geometry: {kind}")
    scale = tuple(scale)
    if len(scale) != 3 or not np.all(np.isfinite(scale)) or min(scale) <= 0:
        raise ValueError("collision_mesh_scale must contain three finite positive values")
    try:
        asset = collision_mesh_asset(resource, scale)
        return asset.geometry, asset.radius
    except Exception as exc:
        raise ValueError(f"could not load collision mesh {resource}: {exc}") from exc


@lru_cache(maxsize=128)
def collision_surface_mesh(kind, dimensions, resource="", scale=()):
    """Shared local-frame surface for FCL meshes and voxel visualization.

    Returned meshes are cached: callers must copy before modifying them.
    Primitive surfaces are tessellations for display only; FCL uses exact shapes.
    """
    if kind != 4:
        collision_geometry(kind, dimensions, resource, scale)  # common validation
        if kind == 1:
            return trimesh.creation.icosphere(subdivisions=3, radius=dimensions[0])
        if kind == 2:
            return trimesh.creation.box(extents=dimensions)
        return trimesh.creation.cylinder(radius=dimensions[0], height=dimensions[1], sections=64)
    if len(scale) != 3 or not np.all(np.isfinite(scale)) or min(scale) <= 0:
        raise ValueError("collision_mesh_scale must contain three finite positive values")
    # Collision and voxelization need surfaces only. Loading visual OBJ materials
    # retains large decoded textures in every cached copy across scene switches.
    loaded = trimesh.load(str(resolve_collision_mesh(resource)), force="scene", skip_materials=True)
    mesh = loaded.to_geometry() if isinstance(loaded, trimesh.Scene) else loaded
    mesh = mesh.copy()
    mesh.visual = trimesh.visual.ColorVisuals(mesh=mesh)
    mesh.apply_scale(scale)
    if not len(mesh.vertices) or not len(mesh.faces) or not np.all(np.isfinite(mesh.vertices)):
        raise ValueError("mesh is empty or non-finite")
    return mesh


def geometry_from_obstacle(obstacle):
    p, q = obstacle.pose.position, obstacle.pose.orientation
    v, w = obstacle.twist.linear, obstacle.twist.angular
    if not np.all(np.isfinite([p.x, p.y, p.z, q.x, q.y, q.z, q.w, v.x, v.y, v.z, w.x, w.y, w.z])):
        raise ValueError(f"non-finite state for obstacle {obstacle.id}")
    return collision_geometry(
        int(obstacle.collision_type), tuple(obstacle.collision_dimensions),
        obstacle.collision_mesh_resource, tuple(obstacle.collision_mesh_scale),
    )


def distance_with_nearest(first, second):
    """Return distance and world-frame endpoints in caller order.

    FCL's BVH/shape dispatch orders results mesh-first even when arguments are
    reversed. Some builds additionally return BVH/sphere endpoints in each
    object's local frame. Validate the sphere endpoint before accepting it.
    """
    a, b = first, second
    swapped = not isinstance(a['geom'], fcl.BVHModel) and isinstance(b['geom'], fcl.BVHModel)
    if swapped:
        a, b = b, a
    result = fcl.DistanceResult()
    distance = float(fcl.distance(a['fcl_obj'], b['fcl_obj'],
                     fcl.DistanceRequest(enable_nearest_points=True), result))
    points = np.asarray(result.nearest_points, dtype=float)
    if points.shape != (2, 3) or not np.isfinite(distance) or not np.all(np.isfinite(points)):
        raise ValueError('FCL returned invalid nearest points')
    if distance > 0 and isinstance(a['geom'], fcl.BVHModel) and isinstance(b['geom'], fcl.Sphere):
        center = b['fcl_obj'].getTranslation()
        radius = b['geom'].radius

        def valid(candidate):
            delta = candidate[0] - center
            length = np.linalg.norm(delta)
            if length <= radius:
                return False
            expected = center + radius * delta / length
            return (np.allclose(candidate[1], expected, atol=1e-5, rtol=1e-6)
                    and np.isclose(np.linalg.norm(candidate[0] - candidate[1]), distance, atol=1e-5))

        if not valid(points):
            points = np.array([body['fcl_obj'].getRotation() @ point + body['fcl_obj'].getTranslation()
                               for body, point in zip((a, b), points)])
            if not valid(points):
                raise ValueError('FCL mesh/sphere nearest points failed world-frame validation')
    if swapped:
        points = points[::-1]
    return distance, points[0], points[1]
