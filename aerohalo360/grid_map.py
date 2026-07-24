"""
grid_map.py — 笛卡尔占据栅格地图

将 72 扇区感知数据 + GPS 位置累积为全局栅格地图。
滑动窗口: 以无人机当前位置为中心, 旧栅格移出范围后被丢弃。

更新逻辑:
  每帧收到 72 扇区距离值 + GPS 位置 + 偏航角
    → 将每个扇区的距离沿射线方向投影到栅格
    → Bresenham 画线: 射线经过的栅格标 free, 终点标 occupied
    → 概率更新 (非二值), 支持障碍动态消失

用法:
  grid = GridMap()
  grid.update(distances_m, lat, lon, heading_deg)
  occupied = grid.is_occupied(row, col)
"""

import math
import time
import numpy as np

from aerohalo360.pipeline import NUM_SECTORS, MAX_DISTANCE_M

# ── 常量 ──
RAD2DEG = 180.0 / math.pi
DEG2RAD = math.pi / 180.0
EARTH_RADIUS_M = 6378137.0

# ── 默认参数 ──
DEFAULT_RESOLUTION_M = 2.0       # 每格 2m
DEFAULT_GRID_SIZE = 250          # 250×250 = 500m 范围
RAY_MAX_LENGTH_M = 40.0          # 单帧射线最远距离 (LiDAR 有效范围)
OCCUPANCY_INC = 0.3              # 观测到障碍, 概率增量
OCCUPANCY_DECAY = 0.95           # 观测到自由, 概率衰减系数
OCCUPANCY_THRESH = 0.6           # 超过此值判定为占据
OBSOLETE_TIME_S = 5.0            # 栅格超过此时间未被观测 → 衰减
UNOBSERVED = -1.0                # 未观测标记


class GridMap:
    """
    滑动窗口笛卡尔占据栅格地图。

    坐标系:
      origin (row=0, col=0) = 地图西北角 (最大 lat, 最小 lon)
      row 增加 → 向南 (lat 减小)
      col 增加 → 向东 (lon 增大)

    存储:
      occupancy: (size, size) float32  — -1=未观测, 0~1=占据概率
      last_seen: (size, size) float32  — 最后观测时间戳 (秒)
    """

    def __init__(self, resolution_m: float = DEFAULT_RESOLUTION_M,
                 grid_size: int = DEFAULT_GRID_SIZE):
        self.resolution = resolution_m
        self.size = grid_size
        self.half = grid_size // 2  # 地图半宽 (cell 数)

        self.occupancy = np.full((grid_size, grid_size), UNOBSERVED, dtype=np.float32)
        self.last_seen = np.zeros((grid_size, grid_size), dtype=np.float32)

        # 地图中心 (GPS)
        self._center_lat = 0.0
        self._center_lon = 0.0
        self._initialized = False

    # ── 坐标转换 ──

    @staticmethod
    def _lat_to_m(lat_deg: float) -> float:
        """纬度 1 度 = 多少米 (近似, WGS84)。"""
        return lat_deg * (math.pi / 180.0) * EARTH_RADIUS_M

    @staticmethod
    def _lon_to_m(lon_deg: float, lat_deg: float) -> float:
        """经度 1 度 = 多少米 (随纬度变化)。"""
        return lon_deg * (math.pi / 180.0) * EARTH_RADIUS_M * math.cos(lat_deg * DEG2RAD)

    def world_to_grid(self, lat: float, lon: float) -> tuple[int, int]:
        """GPS → 栅格坐标。"""
        dlat_m = GridMap._lat_to_m(lat - self._center_lat)
        dlon_m = GridMap._lon_to_m(lon - self._center_lon, self._center_lat)
        # row: 北为正, 地图上方 = 更大 lat
        # col: 东为正, 地图右方 = 更大 lon
        row = self.half - int(round(dlat_m / self.resolution))
        col = self.half + int(round(dlon_m / self.resolution))
        return row, col

    def grid_to_world(self, row: int, col: int) -> tuple[float, float]:
        """栅格坐标 → GPS。"""
        dlat_m = (self.half - row) * self.resolution
        dlon_m = (col - self.half) * self.resolution
        lat = self._center_lat + dlat_m / (math.pi / 180.0 * EARTH_RADIUS_M)
        lon = self._center_lon + dlon_m / (math.pi / 180.0 * EARTH_RADIUS_M
                                             * math.cos(self._center_lat * DEG2RAD))
        return lat, lon

    def _in_bounds(self, row: int, col: int) -> bool:
        return 0 <= row < self.size and 0 <= col < self.size

    # ── 地图滑动 ──

    def _slide_to(self, new_lat: float, new_lon: float):
        """将地图中心平移到新 GPS 位置, 平移已有数据。"""
        if not self._initialized:
            self._center_lat = new_lat
            self._center_lon = new_lon
            self._initialized = True
            return

        old_row, old_col = self.world_to_grid(self._center_lat, self._center_lon)
        self._center_lat = new_lat
        self._center_lon = new_lon
        new_row, new_col = self.world_to_grid(self._center_lat, self._center_lon)

        drow = new_row - old_row
        dcol = new_col - old_col

        if drow == 0 and dcol == 0:
            return

        # 平移
        new_occ = np.full_like(self.occupancy, UNOBSERVED)
        new_seen = np.zeros_like(self.last_seen)

        # 计算重叠区域
        src_r0 = max(0, drow)
        src_r1 = min(self.size, self.size + drow)
        src_c0 = max(0, dcol)
        src_c1 = min(self.size, self.size + dcol)

        dst_r0 = max(0, -drow)
        dst_r1 = min(self.size, self.size - drow)
        dst_c0 = max(0, -dcol)
        dst_c1 = min(self.size, self.size - dcol)

        if src_r1 > src_r0 and src_c1 > src_c0:
            new_occ[dst_r0:dst_r1, dst_c0:dst_c1] = \
                self.occupancy[src_r0:src_r1, src_c0:src_c1]
            new_seen[dst_r0:dst_r1, dst_c0:dst_c1] = \
                self.last_seen[src_r0:src_r1, src_c0:src_c1]

        self.occupancy = new_occ
        self.last_seen = new_seen

    # ── 主更新 ──

    def update(self, distances_m: np.ndarray,
               lat: float, lon: float, heading_deg: float):
        """
        用一帧 72 扇区数据更新地图。

        Args:
            distances_m: (72,) 每个扇区的障碍距离 (m), MAX_DISTANCE_M=无数据
            lat, lon: 无人机当前 GPS 坐标
            heading_deg: 无人机偏航角 (度, 北=0, 顺时针)
        """
        if len(distances_m) < NUM_SECTORS:
            return

        self._slide_to(lat, lon)
        now = time.time()

        drone_row, drone_col = self.world_to_grid(lat, lon)

        for s in range(NUM_SECTORS):
            d = distances_m[s]
            if d >= MAX_DISTANCE_M or d < 0.01:
                continue

            # 扇区方向 = 偏航 + 扇区角度 (0°=机头, 顺时针)
            # MAVLink OBSTACLE_DISTANCE: increment=5°, 0°=机头前方
            # heading 是北偏东, sector 是机头方向顺时针
            angle_deg = heading_deg + s * (360.0 / NUM_SECTORS)
            angle_rad = angle_deg * DEG2RAD

            # 射线终点在全局坐标系中的偏移
            dx_m = d * math.sin(angle_rad)   # 东向偏移
            dy_m = d * math.cos(angle_rad)   # 北向偏移

            end_row, end_col = self._ray_end(drone_row, drone_col, dx_m, dy_m)

            # Bresenham 画线: drone → obstacle
            self._bresenham_update(
                drone_row, drone_col, end_row, end_col, now, d)

    def _ray_end(self, row: int, col: int, dx_m: float, dy_m: float
                 ) -> tuple[int, int]:
        """计算射线终点栅格 (限制最大范围)。"""
        dist_total = math.sqrt(dx_m * dx_m + dy_m * dy_m)
        if dist_total > RAY_MAX_LENGTH_M:
            scale = RAY_MAX_LENGTH_M / dist_total
            dx_m *= scale
            dy_m *= scale

        dcells = int(round(dx_m / self.resolution))
        dcells_north = int(round(dy_m / self.resolution))
        return row - dcells_north, col + dcells

    def _bresenham_update(self, r0: int, c0: int, r1: int, c1: int,
                          now: float, obstacle_dist_m: float):
        """
        Bresenham 画线 + 概率更新。

        路径上的栅格: 标记为 free (occupancy *= DECAY)
        终点栅格: 标记为 occupied (occupancy += INC)
        射线超过 LiDAR 有效范围时, 不标记终点
        """
        dr = abs(r1 - r0)
        dc = abs(c1 - c0)
        sr = 1 if r1 > r0 else -1
        sc = 1 if c1 > c0 else -1

        if dr > dc:
            err = dr // 2
            r, c = r0, c0
            while r != r1:
                if self._in_bounds(r, c):
                    self._mark_free(r, c, now)
                err -= dc
                if err < 0:
                    err += dr
                    c += sc
                r += sr
            # 最后一步 (r == r1)
            if self._in_bounds(r1, c):
                self._mark_free(r1, c, now)
        else:
            err = dc // 2
            r, c = r0, c0
            while c != c1:
                if self._in_bounds(r, c):
                    self._mark_free(r, c, now)
                err -= dr
                if err < 0:
                    err += dc
                    r += sr
                c += sc
            # 最后一步 (c == c1)
            if self._in_bounds(r, c1):
                self._mark_free(r, c1, now)

        # 终点: 标记障碍 (仅在 LiDAR 有效范围内)
        if obstacle_dist_m < RAY_MAX_LENGTH_M and self._in_bounds(r1, c1):
            self._mark_occupied(r1, c1, now)

    def _mark_free(self, row: int, col: int, now: float):
        """标记该栅格观测到自由空间。"""
        if self.occupancy[row, col] == UNOBSERVED:
            self.occupancy[row, col] = 0.0
        else:
            self.occupancy[row, col] *= OCCUPANCY_DECAY
        self.last_seen[row, col] = now

    def _mark_occupied(self, row: int, col: int, now: float):
        """标记该栅格观测到障碍。"""
        if self.occupancy[row, col] == UNOBSERVED:
            self.occupancy[row, col] = OCCUPANCY_INC
        else:
            self.occupancy[row, col] += OCCUPANCY_INC
        if self.occupancy[row, col] > 1.0:
            self.occupancy[row, col] = 1.0
        self.last_seen[row, col] = now

    # ── 查询 ──

    def is_occupied(self, row: int, col: int) -> bool:
        """该栅格是否判定为障碍。"""
        if not self._in_bounds(row, col):
            return True  # 地图外 = 视为障碍 (保守)
        val = self.occupancy[row, col]
        if val == UNOBSERVED:
            return True  # 未观测 = 视为障碍 (保守, 不穿盲区)
        return val >= OCCUPANCY_THRESH

    def is_observed(self, row: int, col: int) -> bool:
        """该栅格是否已被观测过。"""
        if not self._in_bounds(row, col):
            return False
        return self.occupancy[row, col] != UNOBSERVED

    def get_occupancy(self, row: int, col: int) -> float:
        """获取栅格的占据概率。"""
        if not self._in_bounds(row, col):
            return 1.0
        val = self.occupancy[row, col]
        return 1.0 if val == UNOBSERVED else float(val)

    # ── 时间衰减 ──

    def decay_old(self):
        """衰减超过 OBSOLETE_TIME_S 未被观测的占据栅格。"""
        now = time.time()
        mask = (self.occupancy > 0.0) & (self.occupancy < 1.0)
        stale = (now - self.last_seen) > OBSOLETE_TIME_S
        decay = stale & mask
        self.occupancy[decay] *= 0.9  # 缓慢衰减
        # 衰减到很低 → 标记回未观测
        self.occupancy[(self.occupancy > 0.0) & (self.occupancy < 0.05)] = UNOBSERVED

    # ── 重置 ──

    def reset(self):
        self.occupancy.fill(UNOBSERVED)
        self.last_seen.fill(0.0)
        self._initialized = False
