"""Pure-Python occupancy grid, frontier search and A* used by maze_explorer.

This module has no ROS dependency so the planner can be unit tested on a
machine without ROS/Gazebo installed (see test/test_planning.py).
"""

import heapq
import math

import cv2
import numpy as np

UNKNOWN = -1
FREE = 0
OCCUPIED = 100


class LocalGrid:
    """A square occupancy grid in the odom frame.

    `origin` is the world coordinate of cell (0, 0) (its lower-left corner).
    """

    def __init__(self, resolution=0.1, size=40.0, origin=(-20.0, -20.0)):
        self.resolution = float(resolution)
        self.size = float(size)
        self.origin = (float(origin[0]), float(origin[1]))
        self.width = int(round(size / resolution))
        self.height = self.width
        self.data = np.full((self.height, self.width), UNKNOWN, dtype=np.int8)
        self._inspection_mask = np.zeros_like(self.data, dtype=np.uint8)
        # Inflated copy is refreshed lazily by frontier_path().
        self._inflated = None
        self._inflated_radius = -1

    # ------------------------------------------------------------- geometry
    def world_to_cell(self, x, y):
        col = int(math.floor((x - self.origin[0]) / self.resolution))
        row = int(math.floor((y - self.origin[1]) / self.resolution))
        return col, row

    def cell_to_world(self, col, row):
        return (self.origin[0] + (col + 0.5) * self.resolution,
                self.origin[1] + (row + 0.5) * self.resolution)

    def inside(self, col, row):
        return 0 <= col < self.width and 0 <= row < self.height

    # ------------------------------------------------------------------ map
    def update_scan(self, x, y, yaw, ranges, angle_min, angle_increment,
                    range_min, range_max, max_range=15.0):
        """Ray-cast one LaserScan into the grid (free space + endpoints)."""
        ranges = np.asarray(ranges, dtype=np.float64)
        if ranges.size == 0:
            return
        keep = np.isfinite(ranges) & (ranges > range_min) & (ranges < range_max)
        if not np.any(keep):
            return
        values = ranges[keep]
        angles = yaw + angle_min + np.arange(ranges.size)[keep] * angle_increment
        end_x = x + values * np.cos(angles)
        end_y = y + values * np.sin(angles)
        end_col = ((end_x - self.origin[0]) / self.resolution).astype(np.int32)
        end_row = ((end_y - self.origin[1]) / self.resolution).astype(np.int32)

        # Sample points along each ray every half cell.  A vectorised
        # approach keeps a 720-beam scan below ~2 ms.
        step = self.resolution * 0.6
        samples = np.arange(0.0, max_range, step)
        distances = values[:, None]
        s = samples[None, :]
        valid = s <= distances
        px = x + s * np.cos(angles)[:, None]
        py = y + s * np.sin(angles)[:, None]
        cols = ((px - self.origin[0]) / self.resolution).astype(np.int32)
        rows = ((py - self.origin[1]) / self.resolution).astype(np.int32)
        inside = (valid & (cols >= 0) & (cols < self.width) &
                  (rows >= 0) & (rows < self.height))
        self.data[rows[inside], cols[inside]] = FREE

        inside_end = ((end_col >= 0) & (end_col < self.width) &
                      (end_row >= 0) & (end_row < self.height))
        self.data[end_row[inside_end], end_col[inside_end]] = OCCUPIED
        self._inflated = None

    def inflate(self, radius):
        """Return a binary free mask with obstacles dilated by `radius` [m]."""
        radius_cells = max(0, int(math.ceil(radius / self.resolution)))
        if self._inflated is not None and \
                self._inflated_radius == radius_cells:
            return self._inflated
        blocked = self.data == OCCUPIED
        dilated = blocked.copy()
        for _ in range(radius_cells):
            grown = dilated.copy()
            grown[1:, :] |= dilated[:-1, :]
            grown[:-1, :] |= dilated[1:, :]
            grown[:, 1:] |= dilated[:, :-1]
            grown[:, :-1] |= dilated[:, 1:]
            grown[1:, 1:] |= dilated[:-1, :-1]
            grown[:-1, :-1] |= dilated[1:, 1:]
            grown[1:, :-1] |= dilated[:-1, 1:]
            grown[:-1, 1:] |= dilated[1:, :-1]
            dilated = grown
        # Unknown cells are not traversable either: this prevents A* from
        # planning through unseen space.  Frontier cells themselves remain
        # free, so goals on the frontier are still reachable.
        free = (self.data == FREE) & (~dilated)
        self._inflated = free
        self._inflated_radius = radius_cells
        return free

    def mark_robot(self, col, row):
        if self.inside(col, row):
            self.data[row, col] = FREE
            self._inflated = None

    # ------------------------------------------------------------- frontiers
    def frontier_clusters(self, min_cells=3):
        """Connected clusters of free cells next to unknown cells."""
        free = self.data == FREE
        unknown = self.data == UNKNOWN
        adjacent = np.zeros_like(unknown)
        adjacent[1:, :] |= unknown[:-1, :]
        adjacent[:-1, :] |= unknown[1:, :]
        adjacent[:, 1:] |= unknown[:, :-1]
        adjacent[:, :-1] |= unknown[:, 1:]
        candidate = free & adjacent
        visited = np.zeros_like(candidate)
        clusters = []
        rows, cols = np.nonzero(candidate)
        for start_row, start_col in zip(rows, cols):
            if visited[start_row, start_col]:
                continue
            stack = [(start_row, start_col)]
            visited[start_row, start_col] = True
            cells = []
            while stack:
                row, col = stack.pop()
                cells.append((col, row))
                for dr in (-1, 0, 1):
                    for dc in (-1, 0, 1):
                        if dr == 0 and dc == 0:
                            continue
                        nr, nc = row + dr, col + dc
                        if not (0 <= nr < self.height and
                                0 <= nc < self.width):
                            continue
                        if visited[nr, nc] or not candidate[nr, nc]:
                            continue
                        visited[nr, nc] = True
                        stack.append((nr, nc))
            if len(cells) >= min_cells:
                clusters.append(cells)
        return clusters

    def nearest_frontier(self, x, y, inflation, min_cells=3, excluded=()):
        """Choose the reachable frontier cell with the shortest grid path."""
        free = self.inflate(inflation)
        start = self.world_to_cell(x, y)
        if not self.inside(*start):
            return None
        # Restrict goal selection to the connected component of the vehicle.
        connected = free.astype(np.uint8)
        seed = start
        retreat = []
        if not free[start[1], start[0]]:
            # If EKF drift or a new return puts the start in the inflated
            # margin, leave it along observed free space. Never open a wall.
            radius = int(math.ceil(0.55 / self.resolution))
            x0, y0 = max(0, start[0]-radius), max(0, start[1]-radius)
            window = free[y0:start[1]+radius+1, x0:start[0]+radius+1]
            rows, cols = np.nonzero(window)
            if not len(cols):
                return None
            local = self.data[y0:y0+window.shape[0], x0:x0+window.shape[1]] == FREE
            origin = start[0]-x0, start[1]-y0
            for i in np.argsort(np.hypot(cols-origin[0], rows-origin[1])):
                if line_of_sight(local, origin, (cols[i], rows[i])):
                    seed = int(cols[i])+x0, int(rows[i])+y0
                    retreat = [start]
                    break
            else:
                return None
        cv2.floodFill(connected, None, seed, 2, flags=4)
        reachable = connected == 2
        available = reachable & (self._inspection_mask == 0)
        for gx, gy in excluded:
            cv2.circle(connected, self.world_to_cell(gx, gy),
                       int(math.ceil(0.7 / self.resolution)), 0, -1)
        available &= connected == 2
        if not available.any():
            return None
        unknown = (self.data == UNKNOWN).astype(np.uint8)
        near_unknown = cv2.dilate(unknown, np.ones((3, 3), np.uint8))
        frontier = (near_unknown > 0) & available
        count, labels, stats, _ = cv2.connectedComponentsWithStats(
            frontier.astype(np.uint8), connectivity=8)
        if count > 1:
            large = stats[:, cv2.CC_STAT_AREA] >= min_cells
            large[0] = False
            frontier = large[labels]
        # A lidar can map an entire dead end from the junction. Its interior
        # still needs a camera visit even after the last frontier disappears.
        candidates = frontier if frontier.any() else available
        rows, cols = np.nonzero(candidates)
        clearance = cv2.distanceTransform(free.astype(np.uint8), cv2.DIST_L2, 3)
        score = (np.hypot(cols - start[0], rows - start[1])
                 - np.minimum(clearance[rows, cols], 8))
        idx = np.argmin(score)
        goal = int(cols[idx]), int(rows[idx])
        path = astar(reachable, seed, goal)
        return (goal, retreat + path) if path else None

    def mark_inspected(self, x, y):
        cv2.circle(self._inspection_mask, self.world_to_cell(x, y),
                   int(math.ceil(1.2 / self.resolution)), 1, -1)



# --------------------------------------------------------------------- A*
NEIGHBOURS = ((-1, 0), (1, 0), (0, -1), (0, 1),
              (-1, -1), (-1, 1), (1, -1), (1, 1))


def astar(free, start, goal):
    """8-connected A* on a boolean free mask.  Returns [(col,row), ...]."""
    width = free.shape[1]
    height = free.shape[0]
    sx, sy = start
    gx, gy = goal
    if not (0 <= sx < width and 0 <= sy < height):
        return None
    if not (0 <= gx < width and 0 <= gy < height):
        return None
    if not free[gy, gx]:
        return None
    if not free[sy, sx]:
        return None
    start_key = sy * width + sx
    goal_key = gy * width + gx
    open_heap = [(0.0, start_key)]
    came = {start_key: -1}
    cost = {start_key: 0.0}
    closed = set()
    while open_heap:
        _, key = heapq.heappop(open_heap)
        if key in closed:
            continue
        closed.add(key)
        if key == goal_key:
            path = []
            node = key
            while node != -1:
                path.append((node % width, node // width))
                node = came[node]
            return path[::-1]
        col, row = key % width, key // width
        for dc, dr in NEIGHBOURS:
            nc, nr = col + dc, row + dr
            if not (0 <= nc < width and 0 <= nr < height):
                continue
            if not free[nr, nc]:
                continue
            if dc and dr:
                # do not cut obstacle corners
                if not (free[row, nc] and free[nr, col]):
                    continue
                step = 1.41421356
            else:
                step = 1.0
            nkey = nr * width + nc
            if nkey in closed:
                continue
            new_cost = cost[key] + step
            if new_cost < cost.get(nkey, 1e18):
                cost[nkey] = new_cost
                came[nkey] = key
                heuristic = math.hypot(gx - nc, gy - nr)
                heapq.heappush(open_heap, (new_cost + heuristic, nkey))
    return None


def line_of_sight(free, a, b):
    """True if the straight segment between two cells only crosses free cells."""
    ax, ay = a
    bx, by = b
    steps = int(max(abs(bx - ax), abs(by - ay))) + 1
    for k in range(steps + 1):
        t = k / float(steps)
        col = int(round(ax + (bx - ax) * t))
        row = int(round(ay + (by - ay) * t))
        if not free[row, col]:
            return False
    return True


def smooth_path(free, path):
    """Greedy line-of-sight shortcutting of an A* cell path."""
    if not path:
        return path
    out = [path[0]]
    index = 0
    while index < len(path) - 1:
        nxt = index + 1
        for candidate in range(len(path) - 1, index, -1):
            if line_of_sight(free, path[index], path[candidate]):
                nxt = candidate
                break
        out.append(path[nxt])
        index = nxt
    return out
