"""Observed point-map geometry for an offline simulation prototype.

Observed mode requires local support at every terrain vertex. Flat mode makes
an explicit floor/low-step assumption and records observed and assumed coverage
separately. This is not surveyed ground truth or a certified traversable surface.
"""
from dataclasses import asdict, dataclass
import math

import numpy as np
from scipy.spatial import cKDTree, Delaunay, QhullError


@dataclass(frozen=True)
class ReconstructionConfig:
    ground_mode: str = 'observed'
    flat_ground_threshold: float = .15
    ground_resolution: float = .2
    support_radius: float = .2
    ground_band: float = .3
    plane_residual: float = .04
    max_ground_span: float = .08
    fallback_max_edge: float = .4
    ground_clearance: float = .07
    obstacle_voxel: float = .2
    corridor_radius: float = 8.
    max_grid_nodes: int = 500_000
    max_obstacle_voxels: int = 100_000

    def __post_init__(self):
        if self.ground_mode not in ('observed', 'flat'):
            raise ValueError('ground_mode must be observed or flat')
        for name, value in asdict(self).items():
            if name == 'ground_mode':
                continue
            if name == 'flat_ground_threshold':
                if not math.isfinite(value) or value < 0:
                    raise ValueError('flat_ground_threshold must be nonnegative and finite')
                continue
            if not math.isfinite(value) or value <= 0:
                raise ValueError(name + ' must be positive and finite')
        if not .05 <= self.ground_resolution <= 1. or not .05 <= self.obstacle_voxel <= 1.:
            raise ValueError('Geometry resolutions must be within 0.05..1 metre')
        if self.support_radius > 1.5 * self.ground_resolution:
            raise ValueError('Support radius must not bridge more than 1.5 grid cells')
        if any(type(getattr(self, key)) is not int for key in
               ['max_grid_nodes', 'max_obstacle_voxels']):
            raise ValueError('Geometry count limits must be integers')


def valid_anchors(anchors):
    value = np.asarray(anchors, dtype=float)
    if value.ndim != 3 or value.shape[1:] != (4, 4) or len(value) < 2 or not np.isfinite(value).all():
        raise ValueError('At least two finite 4x4 base poses are required')
    if (not np.allclose(value[:, 3], [0, 0, 0, 1], atol=1e-6)
            or not np.allclose(value[:, :3, :3] @ value[:, :3, :3].transpose(0, 2, 1),
                               np.eye(3), atol=1e-5)
            or not np.allclose(np.linalg.det(value[:, :3, :3]), 1, atol=1e-5)):
        raise ValueError('Base poses must be proper rigid transforms')
    return value


def grid_height(grid, x, y):
    """Height on the same mesh diagonal; unknown cells have no surface."""
    u, v = (x - grid['ox']) / grid['res'], (y - grid['oy']) / grid['res']
    if not (0 <= u < grid['w'] - 1 and 0 <= v < grid['h'] - 1):
        return None
    i, j = int(u), int(v)
    if not grid['cell_valid'][j * (grid['w'] - 1) + i]:
        return None
    z = grid['height']
    h00, h10 = z[j * grid['w'] + i:j * grid['w'] + i + 2]
    h01, h11 = z[(j + 1) * grid['w'] + i:(j + 1) * grid['w'] + i + 2]
    a, b = u - i, v - j
    return (h00 + a * (h10 - h00) + b * (h11 - h10) if a >= b
            else h00 + b * (h01 - h00) + a * (h11 - h01))


def voxel_surface(indices, size):
    """Expose only cube faces without an occupied neighbour, with outward winding."""
    occupied = set(map(tuple, np.asarray(indices, dtype=np.int64)))
    faces = [((-1, 0, 0), [(0, 0, 0), (0, 0, 1), (0, 1, 1), (0, 1, 0)]),
             ((1, 0, 0), [(1, 0, 0), (1, 1, 0), (1, 1, 1), (1, 0, 1)]),
             ((0, -1, 0), [(0, 0, 0), (1, 0, 0), (1, 0, 1), (0, 0, 1)]),
             ((0, 1, 0), [(0, 1, 0), (0, 1, 1), (1, 1, 1), (1, 1, 0)]),
             ((0, 0, -1), [(0, 0, 0), (0, 1, 0), (1, 1, 0), (1, 0, 0)]),
             ((0, 0, 1), [(0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1)])]
    result = []
    for index in sorted(occupied):
        for delta, corners in faces:
            if tuple(a + b for a, b in zip(index, delta)) in occupied:
                continue
            vertices = (np.asarray(corners) + index) * size
            result.extend([vertices[[0, 1, 2]], vertices[[0, 2, 3]]])
    return np.asarray(result, dtype=float).reshape(-1, 3, 3)


def triangle_support(points, queries, config):
    """Bounded interpolation inside observed triangles; never extrapolate.

Every candidate near the query must agree with the triangle plane. This rejects
multiple height layers and noisy/vertical returns instead of selecting whichever
triangle would make the ground continuous.
"""
    points, queries = np.asarray(points, dtype=float), np.asarray(queries, dtype=float)
    heights = np.zeros(len(queries))
    accepted = np.zeros(len(queries), dtype=bool)
    counts = np.zeros(len(queries), dtype=np.int32)
    if len(points) < 3 or not len(queries):
        return heights, accepted, counts
    _, unique = np.unique(points[:, :2], axis=0, return_index=True)
    vertices = points[unique]
    if len(vertices) < 3:
        return heights, accepted, counts
    try:
        triangulation = Delaunay(vertices[:, :2])
    except QhullError:
        return heights, accepted, counts
    simplex = triangulation.find_simplex(queries)
    tree = cKDTree(points[:, :2])
    for index in np.flatnonzero(simplex >= 0):
        triangle = vertices[triangulation.simplices[simplex[index]]]
        edges = triangle[:, :2] - np.roll(triangle[:, :2], 1, axis=0)
        if (np.max(np.linalg.norm(edges, axis=1)) > config.fallback_max_edge
                or np.ptp(triangle[:, 2]) > config.max_ground_span):
            continue
        # Local coordinates avoid conditioning the fit on a large ENU offset.
        design = np.column_stack([triangle[:, :2] - queries[index], np.ones(3)])
        try:
            plane = np.linalg.solve(design, triangle[:, 2])
            barycentric = np.linalg.solve(np.vstack([triangle[:, :2].T, np.ones(3)]),
                                          np.r_[queries[index], 1.])
        except np.linalg.LinAlgError:
            continue
        if (np.any(barycentric < -1e-10) or np.any(barycentric > 1 + 1e-10)
                or np.linalg.norm(plane[:2]) > math.tan(math.radians(30))):
            continue
        local = points[tree.query_ball_point(queries[index], config.fallback_max_edge)]
        residual = local[:, 2] - ((local[:, :2] - queries[index]) @ plane[:2] + plane[2])
        if len(local) < 3 or np.any(abs(residual) > config.plane_residual):
            continue
        heights[index], accepted[index], counts[index] = plane[2], True, len(local)
    return heights, accepted, counts


def reconstruct(points, anchors, base_height, config=ReconstructionConfig()):
    """Return observed terrain, or an explicitly assumed flat-floor experiment."""
    anchors = valid_anchors(anchors)
    points = np.asarray(points)
    if (points.ndim != 2 or points.shape[1] not in (3, 4) or len(points) < 3
            or not np.isfinite(points).all()):
        raise ValueError('A finite nonempty XYZ or XYZI point map is required')
    if not math.isfinite(base_height) or not 0 <= base_height <= 2:
        raise ValueError('Recorded base height must be finite and within 0..2 metres')
    anchor_tree = cKDTree(anchors[:, :2, 3])
    distance, near = anchor_tree.query(points[:, :2])
    inside = distance <= config.corridor_radius
    p = np.asarray(points[inside, :3], dtype=float)
    if len(p) < 3:
        raise ValueError('No observations in the selected anchor corridor')
    expected_ground = anchors[near[inside], 2, 3] - base_height
    candidate = p[abs(p[:, 2] - expected_ground) <= config.ground_band]
    if len(candidate) < 3 and config.ground_mode == 'observed':
        raise ValueError('No ground observations near recorded base height')
    # Repeated returns in one small bin are not independent supporting samples.
    _, unique = np.unique(np.floor(candidate / .025).astype(np.int64), axis=0, return_index=True)
    candidate = candidate[unique]
    res = config.ground_resolution
    bounds = (np.vstack([p[:, :2], anchors[:, :2, 3]])
              if config.ground_mode == 'flat' else p[:, :2])
    lower = np.floor(bounds.min(axis=0) / res) * res
    upper = np.ceil(bounds.max(axis=0) / res) * res
    w, h = np.rint((upper - lower) / res).astype(int) + 1
    if min(w, h) < 2 or w * h > config.max_grid_nodes:
        raise ValueError('Selected world grid is empty or too large; select a shorter interval')
    xx, yy = np.meshgrid(lower[0] + np.arange(w) * res, lower[1] + np.arange(h) * res)
    xy = np.column_stack([xx.ravel(), yy.ravel()])
    z = np.zeros(len(xy))
    valid = np.zeros(len(xy), dtype=bool)
    fallback_eligible = np.zeros(len(xy), dtype=bool)
    support = np.zeros(len(xy), dtype=np.int32)
    neighbours = cKDTree(candidate[:, :2]).query_ball_point(xy, config.support_radius)
    for index, entries in enumerate(neighbours):
        if len(entries) < 3:
            fallback_eligible[index] = True
            continue
        sample = candidate[entries]
        # Select the lower local surface, so a wall top does not replace visible ground.
        level = np.quantile(sample[:, 2], .25)
        sample = sample[abs(sample[:, 2] - level) <= config.plane_residual * 2]
        if len(sample) < 3:
            continue
        design = np.column_stack([sample[:, :2] - xy[index], np.ones(len(sample))])
        if np.linalg.matrix_rank(design) < 3:
            fallback_eligible[index] = True
            continue
        plane = np.linalg.lstsq(design, sample[:, 2], rcond=None)[0]
        if (np.linalg.norm(plane[:2]) > math.tan(math.radians(30))
                or np.max(abs(design @ plane - sample[:, 2])) > config.plane_residual):
            continue
        z[index], valid[index], support[index] = plane[2], True, len(sample)
    # A failed slope/noise fit cannot be overridden by a convenient triangle.
    fallback_indices = np.flatnonzero(fallback_eligible)
    new_z, accepted, new_counts = triangle_support(candidate, xy[fallback_indices], config)
    new_indices = fallback_indices[accepted]
    z[new_indices], valid[new_indices], support[new_indices] = new_z[accepted], True, new_counts[accepted]
    triangle_supported = np.zeros(len(xy), dtype=bool)
    triangle_supported[new_indices] = True
    heights, nodes = z.reshape(h, w), valid.reshape(h, w)
    cell_valid = nodes[:-1, :-1] & nodes[:-1, 1:] & nodes[1:, :-1] & nodes[1:, 1:]
    corners = np.stack([heights[:-1, :-1], heights[:-1, 1:], heights[1:, :-1], heights[1:, 1:]])
    cell_valid &= np.ptp(corners, axis=0) <= config.max_ground_span
    observation_mask = cell_valid.copy()
    observed_nodes = int(valid.sum())
    flat_z = float(anchors[0, 2, 3] - base_height)
    if config.ground_mode == 'flat':
        # Only selected-anchor corridor cells inside the recorded/route bounds
        # receive assumed floor. Their existence is not an observation.
        valid = anchor_tree.query(xy)[0] <= config.corridor_radius
        nodes = valid.reshape(h, w)
        cell_valid = nodes[:-1, :-1] & nodes[:-1, 1:] & nodes[1:, :-1] & nodes[1:, 1:]
        z[:] = flat_z
        heights = z.reshape(h, w)
    assumed_ground_mask = cell_valid & ~observation_mask
    ground = []
    for j, i in np.argwhere(cell_valid):
        vertices = np.array([[xx[j, i], yy[j, i], heights[j, i]],
                             [xx[j, i + 1], yy[j, i + 1], heights[j, i + 1]],
                             [xx[j + 1, i + 1], yy[j + 1, i + 1], heights[j + 1, i + 1]],
                             [xx[j + 1, i], yy[j + 1, i], heights[j + 1, i]]])
        ground.extend([vertices[[0, 1, 2]], vertices[[0, 2, 3]]])
    if not ground:
        raise ValueError('No terrain cells have four supported vertices')
    grid = dict(w=int(w), h=int(h), res=res, ox=float(lower[0]), oy=float(lower[1]),
                height=z.tolist(), valid=valid.tolist(), cell_valid=cell_valid.ravel().tolist(),
                support_counts=support.tolist(), triangle_supported=triangle_supported.tolist(),
                invalid_height='placeholder; cell_valid is authoritative')
    if config.ground_mode == 'flat':
        relative_height = p[:, 2] - expected_ground
        # Decimal-metre subtraction can place an equal boundary a few ULPs above
        # the threshold. This numerical tolerance is far below map resolution.
        above_floor = relative_height > config.flat_ground_threshold + 1e-10
        obstacle_points = p[above_floor].copy()
        obstacle_points[:, 2] = flat_z + relative_height[above_floor]
    else:
        # Ground returns are removed only where a supported mesh explains their height.
        observed_height = np.array([grid_height(grid, *point[:2]) for point in p], dtype=float)
        is_ground = np.isfinite(observed_height) & (abs(p[:, 2] - observed_height) <= config.ground_clearance)
        obstacle_points = p[~is_ground]
    occupied = np.unique(np.floor(obstacle_points / config.obstacle_voxel).astype(np.int64), axis=0)
    if len(occupied) > config.max_obstacle_voxels:
        raise ValueError('Too many occupied voxels; select a shorter interval')
    obstacle_mesh = voxel_surface(occupied, config.obstacle_voxel)
    columns = {}
    for ix, iy, iz in occupied:
        key = (int(ix), int(iy))
        old = columns.get(key, (int(iz), int(iz)))
        columns[key] = (min(old[0], int(iz)), max(old[1], int(iz)))
    obstacles = []
    size = config.obstacle_voxel
    for (ix, iy), (bottom, top) in sorted(columns.items()):
        x, y = ix * size, iy * size
        obstacles.append(dict(id=f'voxel_{ix}_{iy}', type='polygon', source='recorded_voxel',
                              poly=[[x, y], [x + size, y], [x + size, y + size], [x, y + size]],
                              z0=bottom * size, z1=(top + 1) * size))
    return dict(grid=grid, ground=np.asarray(ground), obstacles=obstacle_mesh,
                observation_mask=observation_mask, assumed_ground_mask=assumed_ground_mask,
                ground_model=dict(mode=config.ground_mode,
                    flat_z=flat_z if config.ground_mode == 'flat' else None,
                    flat_ground_threshold=config.flat_ground_threshold if config.ground_mode == 'flat' else None,
                    obstacle_height_reference=(
                        'nearest selected base-anchor Z minus recorded base height'
                        if config.ground_mode == 'flat' else 'unchanged relative LiDAR map XYZ'),
                    observation_mask='original observed surface support, independent of assumed floor',
                    assumed_ground_mask='floor cells without original observed surface support',
                    flattening_applies_to='all floor cells' if config.ground_mode == 'flat' else None),
                obstacle_records=obstacles, occupied_voxels=occupied,
                summary=dict(input_points=len(points), cropped_points=len(p), ground_candidates=len(candidate),
                             supported_nodes=observed_nodes, supported_cells=int(observation_mask.sum()),
                             floor_cells=int(cell_valid.sum()), assumed_ground_cells=int(assumed_ground_mask.sum()),
                             triangle_supported_nodes=int(triangle_supported.sum()),
                             plane_supported_nodes=int(observed_nodes - triangle_supported.sum()),
                             grid_cells=int(cell_valid.size), occupied_voxels=len(occupied),
                             ground_triangles=len(ground), obstacle_triangles=len(obstacle_mesh)))
