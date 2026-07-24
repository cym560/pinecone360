"""
astar_planner.py — A* 全局路径搜索

在 GridMap 上搜索从起点到目标的最优路径。

特性:
  - 8 邻域搜索
  - 障碍距离惩罚 (路径倾向于穿过开阔区域)
  - 路径稀疏化 (Douglas-Peucker, 压缩中间直线点)
  - 超时保护

用法:
  planner = AStarPlanner(grid_map)
  waypoints = planner.plan(start_lat, start_lon, goal_lat, goal_lon)
  # waypoints: [(lat, lon), ...] 或 None (无路)
"""

import heapq
import math
import time
import numpy as np

DEG2RAD = math.pi / 180.0
EARTH_RADIUS_M = 6378137.0

# ── 默认参数 ──
OBSTACLE_COST_WEIGHT = 5.0     # 障碍距离惩罚权重 (越高路径越保守)
OBSTACLE_INFLUENCE_M = 6.0     # 障碍影响半径 (m), 此范围内有代价惩罚
PLAN_TIMEOUT_S = 0.5           # A* 搜索超时 (秒)
MAX_ITERATIONS = 50000         # A* 搜索最大迭代次数
DOUGLAS_EPSILON_M = 3.0        # 路径稀疏化容差 (m)


# ── 8 邻域方向 (row_offset, col_offset, cost_multiplier) ──
# 对角线代价 ×√2
NEIGHBORS_8 = [
    (-1,  0, 1.0),          # 北
    (-1,  1, 1.41421356),   # 东北
    ( 0,  1, 1.0),          # 东
    ( 1,  1, 1.41421356),   # 东南
    ( 1,  0, 1.0),          # 南
    ( 1, -1, 1.41421356),   # 西南
    ( 0, -1, 1.0),          # 西
    (-1, -1, 1.41421356),   # 西北
]


class AStarPlanner:
    """A* 路径搜索器。"""

    def __init__(self, grid_map, obstacle_cost_weight: float = OBSTACLE_COST_WEIGHT):
        self._grid = grid_map
        self._cost_weight = obstacle_cost_weight

    def plan(self, start_lat: float, start_lon: float,
             goal_lat: float, goal_lon: float) -> list[tuple[float, float]] | None:
        """
        搜索从 start 到 goal 的最优路径。

        Returns:
            GPS 航点列表 (从起点到终点), 或 None
        """
        start = self._grid.world_to_grid(start_lat, start_lon)
        goal = self._grid.world_to_grid(goal_lat, goal_lon)

        # 起点/终点超出地图范围 → 不可规划
        if not self._grid._in_bounds(start[0], start[1]):
            return None
        if not self._grid._in_bounds(goal[0], goal[1]):
            return None

        # 起点或终点被占据
        if self._grid.is_occupied(start[0], start[1]):
            return None
        if self._grid.is_occupied(goal[0], goal[1]):
            return None

        return self._search_grid(start, goal)

    def _heuristic(self, r1: int, c1: int, r2: int, c2: int) -> float:
        """启发式: 欧氏距离 (cell 数) × 分辨率。"""
        dist_cells = math.sqrt((r1 - r2) ** 2 + (c1 - c2) ** 2)
        return dist_cells * self._grid.resolution

    def _obstacle_cost(self, row: int, col: int) -> float:
        """
        计算该栅格的障碍距离惩罚。
        查找 nearest 占据栅格: 周围 INFLUENCE_RANGE 内任何被占据的栅格
        → 如果有, 加上 exp(-dist / scale) 的惩罚
        """
        # 简化: 检查该栅格本身和邻近栅格的占据概率
        occ = self._grid.get_occupancy(row, col)
        if occ >= 0.3:
            return self._cost_weight * occ

        # 快速邻域检查 (半径 3 cells ≈ 6m @ 2m res)
        infl_cells = int(OBSTACLE_INFLUENCE_M / self._grid.resolution)
        best_occ = 0.0
        for dr in range(-infl_cells, infl_cells + 1):
            for dc in range(-infl_cells, infl_cells + 1):
                nr, nc = row + dr, col + dc
                if self._grid._in_bounds(nr, nc):
                    o = self._grid.get_occupancy(nr, nc)
                    if o > best_occ:
                        best_occ = o

        if best_occ >= 0.3:
            return self._cost_weight * best_occ
        return 0.0

    def _search_grid(self, start: tuple[int, int], goal: tuple[int, int]
                     ) -> list[tuple[float, float]] | None:
        """在栅格坐标上执行 A*。"""
        t0 = time.time()

        g_score = np.full((self._grid.size, self._grid.size), np.inf, dtype=np.float32)
        g_score[start] = 0.0

        open_set = [(self._heuristic(*start, *goal), start[0], start[1])]
        came_from: dict[tuple[int, int], tuple[int, int]] = {}
        closed = set()
        iterations = 0

        while open_set:
            iterations += 1
            if iterations > MAX_ITERATIONS:
                return None
            if time.time() - t0 > PLAN_TIMEOUT_S:
                return None

            f, r, c = heapq.heappop(open_set)

            if (r, c) in closed:
                continue
            closed.add((r, c))

            # 到达目标
            if (r, c) == goal:
                path_cells = self._reconstruct(came_from, start, goal)
                return self._simplify_path(path_cells)

            current_g = g_score[r, c]

            for dr, dc, mult in NEIGHBORS_8:
                nr, nc = r + dr, c + dc

                if (nr, nc) in closed:
                    continue
                if not self._grid._in_bounds(nr, nc):
                    continue
                if self._grid.is_occupied(nr, nc):
                    continue

                dist = self._grid.resolution * mult
                obs_cost = self._obstacle_cost(nr, nc)
                step_cost = dist + obs_cost
                tentative_g = current_g + step_cost

                if tentative_g < g_score[nr, nc]:
                    g_score[nr, nc] = tentative_g
                    came_from[(nr, nc)] = (r, c)
                    h = self._heuristic(nr, nc, *goal)
                    heapq.heappush(open_set, (tentative_g + h, nr, nc))

        return None  # 无路

    def _reconstruct(self, came_from: dict, start: tuple[int, int],
                     goal: tuple[int, int]) -> list[tuple[int, int]]:
        """回溯路径: 栅格坐标序列。"""
        path = [goal]
        current = goal
        while current != start:
            if current not in came_from:
                return []
            current = came_from[current]
            path.append(current)
        path.reverse()
        return path

    # ── 路径转 GPS ──

    def _cells_to_gps(self, cells: list[tuple[int, int]]
                      ) -> list[tuple[float, float]]:
        """栅格路径 → GPS 航点列表。"""
        return [self._grid.grid_to_world(r, c) for r, c in cells]

    # ── Douglas-Peucker 路径稀疏化 ──

    def _simplify_path(self, cells: list[tuple[int, int]]
                       ) -> list[tuple[float, float]]:
        """
        稀疏化 + 转 GPS。

        1. Douglas-Peucker: 去掉直线段上的中间点
        2. 每个保留点转 GPS 坐标
        """
        if len(cells) <= 2:
            return self._cells_to_gps(cells)

        gps_points = self._cells_to_gps(cells)
        keep = self._douglas_peucker(gps_points, DOUGLAS_EPSILON_M)
        return keep

    def _douglas_peucker(self, points: list[tuple[float, float]],
                         epsilon_m: float) -> list[tuple[float, float]]:
        """Douglas-Peucker 路径压缩。"""
        if len(points) <= 2:
            return points

        # 找距首尾连线最远的点
        max_dist = 0.0
        max_idx = 0

        for i in range(1, len(points) - 1):
            d = self._point_line_dist(points[i], points[0], points[-1])
            if d > max_dist:
                max_dist = d
                max_idx = i

        if max_dist > epsilon_m:
            left = self._douglas_peucker(points[:max_idx + 1], epsilon_m)
            right = self._douglas_peucker(points[max_idx:], epsilon_m)
            return left[:-1] + right
        else:
            return [points[0], points[-1]]

    @staticmethod
    def _point_line_dist(pt: tuple[float, float],
                         a: tuple[float, float],
                         b: tuple[float, float]) -> float:
        """点到线段的最短距离 (近似, 用纬度差转米)。"""
        # 简化: 用度差 × 111km 估算
        lat_m = abs(pt[0] - a[0]) * 111320.0
        lon_m = abs(pt[1] - a[1]) * 111320.0 * math.cos(a[0] * DEG2RAD)
        # 线段方向向量
        dx = (b[1] - a[1]) * 111320.0 * math.cos(a[0] * DEG2RAD)
        dy = (b[0] - a[0]) * 111320.0
        dist_sq = dx * dx + dy * dy
        if dist_sq < 1e-9:
            return math.sqrt(lat_m * lat_m + lon_m * lon_m)
        # 投影参数 t (0~1)
        t = max(0.0, min(1.0, (lon_m * dx + lat_m * dy) / dist_sq))
        proj_lon = a[1] * 111320.0 * math.cos(a[0] * DEG2RAD) + t * dx
        proj_lat = a[0] * 111320.0 + t * dy
        pt_lon = pt[1] * 111320.0 * math.cos(a[0] * DEG2RAD)
        pt_lat = pt[0] * 111320.0
        return math.sqrt((pt_lat - proj_lat) ** 2 + (pt_lon - proj_lon) ** 2)
