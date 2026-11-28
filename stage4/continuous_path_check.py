"""Conservative circular footprint check on a sampled path and two grids."""
import math


def check_straight_rectangle(start, length, grid, costmap, *, conflict=None):
    """Sweep a padded rectangle with 3 cm tracking and 0.20 rad heading bounds."""
    x, y, yaw = start
    if not all(map(math.isfinite, (*start, length))) or length <= 0:
        raise ValueError('Finite start and positive length required')
    u = math.cos(yaw), math.sin(yaw)
    v = -u[1], u[0]
    center = x + length / 2 * u[0], y + length / 2 * u[1]
    # 2 cm body padding, then heading envelope and 3 cm tracking/stop margin.
    a = .1325 + .0915 * math.sin(.20) + .03 + length / 2
    b = .0915 + .1325 * math.sin(.20) + .03
    axes = ((1., 0.), (0., 1.), u, v)
    dot = lambda p, q: p[0] * q[0] + p[1] * q[1]
    for layer, (data, geometry), blocked in (
            ('static_map', grid, lambda value: value != 0),
            ('global_costmap', costmap, lambda value: value >= 254)):
        width, height, resolution, (ox, oy) = geometry
        if resolution <= 0 or len(data) != width * height:
            raise ValueError('Invalid grid geometry')
        hx, hy = a * abs(u[0]) + b * abs(v[0]), a * abs(u[1]) + b * abs(v[1])
        left, right = math.floor((center[0] - hx - ox) / resolution), math.floor((center[0] + hx - ox) / resolution)
        bottom, top = math.floor((center[1] - hy - oy) / resolution), math.floor((center[1] + hy - oy) / resolution)
        if left < 0 or bottom < 0 or right >= width or top >= height:
            if conflict is not None:
                conflict.update(layer=layer, reason='outside_grid')
            return False
        for row in range(bottom, top + 1):
            for col in range(left, right + 1):
                value = data[row * width + col]
                if not blocked(value):
                    continue
                delta = (ox + (col + .5) * resolution - center[0],
                         oy + (row + .5) * resolution - center[1])
                if all(abs(dot(delta, axis)) <= a * abs(dot(u, axis)) +
                       b * abs(dot(v, axis)) + resolution / 2 * sum(map(abs, axis))
                       for axis in axes):
                    if conflict is not None:
                        conflict.update(layer=layer, cell_col_row=[col, row], cell_value=int(value))
                    return False
    target = x + length * u[0], y + length * u[1]
    return check_swept_circle([(x, y), target], grid, costmap, .03, conflict=conflict)


def goal_endpoint_matches(endpoint, goal, geometry, *, allow_cell_center=False):
    """Accept an exact goal, or the center of its own grid cell for Smac."""
    if not all(map(math.isfinite, (*endpoint, *goal))):
        return False
    if math.dist(endpoint, goal) <= 1e-6:
        return True
    if not allow_cell_center:
        return False
    width, height, resolution, (ox, oy) = geometry
    if not math.isfinite(resolution) or resolution <= 0 or not all(map(math.isfinite, (ox, oy))):
        return False
    col = math.floor((goal[0] - ox) / resolution)
    row = math.floor((goal[1] - oy) / resolution)
    if not (0 <= col < width and 0 <= row < height):
        return False
    center = (ox + (col + .5) * resolution, oy + (row + .5) * resolution)
    return math.dist(endpoint, center) <= 1e-6


def check_swept_circle(points, grid, costmap, radius, *, inflation_center_margin=None,
                       conflict=None, sample_step=.01):
    """Reject any nonfree map cell or lethal/unknown costmap cell under the sweep.

    Grid origins must be axis aligned and share a coordinate frame. The circle
    encloses every possible orientation of the padded robot footprint. The
    half-step expansion covers the gaps between adjacent center samples.
    """
    if (len(points) < 2 or not math.isfinite(radius) or radius <= 0
            or not math.isfinite(sample_step) or sample_step <= 0):
        raise ValueError('A finite positive footprint and at least two points are required')
    if any(len(point) != 2 or not all(map(math.isfinite, point)) for point in points):
        raise ValueError('Path points must be finite 2D coordinates')

    def validate_grid(data, info, lethal, sweep_radius, layer):
        width, height, resolution, origin = info
        if width <= 0 or height <= 0 or resolution <= 0 or len(data) != width * height:
            raise ValueError('Invalid grid geometry')
        step = min(sample_step, resolution / 2)
        expanded = sweep_radius + step / 2
        for segment, (a, b) in enumerate(zip(points, points[1:])):
            count = max(1, math.ceil(math.dist(a, b) / step))
            for index in range(count + 1):
                x = a[0] + (b[0] - a[0]) * index / count
                y = a[1] + (b[1] - a[1]) * index / count
                col_min = math.floor((x - expanded - origin[0]) / resolution)
                col_max = math.floor((x + expanded - origin[0]) / resolution)
                row_min = math.floor((y - expanded - origin[1]) / resolution)
                row_max = math.floor((y + expanded - origin[1]) / resolution)
                if col_min < 0 or row_min < 0 or col_max >= width or row_max >= height:
                    if conflict is not None:
                        conflict.update(layer=layer, segment=segment, path_xy=[x, y],
                                        reason='outside_grid')
                    return False
                for row in range(row_min, row_max + 1):
                    for col in range(col_min, col_max + 1):
                        dx = max(abs(x - (origin[0] + (col + .5) * resolution)) - resolution / 2, 0.)
                        dy = max(abs(y - (origin[1] + (row + .5) * resolution)) - resolution / 2, 0.)
                        if math.hypot(dx, dy) <= expanded and lethal(data[row * width + col]):
                            if conflict is not None:
                                conflict.update(layer=layer, segment=segment, path_xy=[x, y],
                                                cell_col_row=[col, row],
                                                cell_xy=[origin[0] + (col + .5) * resolution,
                                                         origin[1] + (row + .5) * resolution],
                                                cell_value=int(data[row * width + col]),
                                                edge_distance_m=math.hypot(dx, dy),
                                                required_distance_m=expanded)
                            return False
        return True

    if inflation_center_margin is not None and (
        not math.isfinite(inflation_center_margin) or not 0 <= inflation_center_margin <= radius
    ):
        raise ValueError('Invalid inflation center margin')
    threshold = 253 if inflation_center_margin is None else 254
    return (validate_grid(grid[0], grid[1], lambda value: value != 0, radius, 'static_map')
            and validate_grid(costmap[0], costmap[1], lambda value: value >= threshold, radius,
                              'global_costmap')
            and (inflation_center_margin is None or validate_grid(
                costmap[0], costmap[1], lambda value: value == 253, inflation_center_margin,
                'inflation')))
