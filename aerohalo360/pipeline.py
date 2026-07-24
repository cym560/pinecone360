"""
AeroHalo360 核心处理管线 — 纯 numpy/scipy 实现。

管线流程:
  原始点云 (N,3) + tag (N,) + 姿态 + 地速
    → [0] 置信度过滤 (雨/雾/尘 tag 剔除)
    → [1] 姿态补偿 (俯仰/横滚旋转)
    → [2] 空间过滤 (距离 + 高度 + CropBox 自屏蔽)
    → [3] 降采样去噪 (VoxelGrid + RadiusOutlier)
    → [4] 扇区分仓 (72×5° + 自适应 radial bin)
    → [5] 时域滤波 (不对称平滑 + 扇区空间关联)
    → [6] 角度膨胀 (飞行器半径 + 安全余量)
    → 72 个距离值 (米)

不依赖 ROS 2 — 核心算法可独立测试。
"""

import logging
from dataclasses import dataclass, field
from typing import Optional

import numpy as np

try:
    from scipy.spatial import cKDTree  # noqa: F401
    HAS_SCIPY = True
except ImportError:
    HAS_SCIPY = False

logger = logging.getLogger(__name__)

# ---------------------------------------------------------------------------
# 常量
# ---------------------------------------------------------------------------
NUM_SECTORS = 72
SECTOR_DEG = 360.0 / NUM_SECTORS  # 5°
MAX_DISTANCE_M = 10.0
INVALID_CM = 65535  # MAVLink "无数据"
RAD2DEG = 180.0 / np.pi
DEG2RAD = np.pi / 180.0

# 自适应 radial bin 配置
# (起始距离, bin宽度, bin数量)
ADAPTIVE_BINS_CFG = [
    (0.0,  0.10, 5),    # 0    ~ 0.5m:  高精度
    (0.5,  0.25, 10),   # 0.5  ~ 3.0m:  中精度
    (3.0,  0.50, 14),   # 3.0  ~ 10.0m: 低精度
]

# 扇区空间关联: 匹配容差 (bin数)
SPATIAL_MATCH_TOLERANCE = 2  # ±2 bins = ±0.5m (对于 0.25m bin)

# 极坐标占据网格规格
OCCUPANCY_GRID_BINS = 40       # 10m / 0.25m (默认 bin)
OCCUPANCY_GRID_SECTORS = 72


# ===================================================================
# 数据类
# ===================================================================

@dataclass
class FlightState:
    """来自飞控的实时状态，用于动态参数调整。"""
    pitch_deg: float = 0.0      # 俯仰角 (前倾为正)
    roll_deg: float = 0.0       # 横滚角 (右倾为正)
    groundspeed_ms: float = 0.0 # 地速 (m/s)

    def has_significant_attitude(self, threshold_deg: float = 5.0) -> bool:
        """姿态是否大到需要补偿。"""
        return abs(self.pitch_deg) > threshold_deg or abs(self.roll_deg) > threshold_deg


@dataclass
class PipelineStats:
    """管线统计 (用于 watchdog 和调试)。"""
    raw_points: int = 0
    filtered_points: int = 0
    sectors_with_obstacle: int = 0
    processing_time_ms: float = 0.0
    attitude_compensated: bool = False
    tag_filtered: int = 0


# ===================================================================
# [0] 置信度过滤 — 雨/雾/尘 tag
# ===================================================================

def filter_by_confidence(
    points: np.ndarray,
    tag: np.ndarray,
    min_confidence: int = 1,
) -> tuple[np.ndarray, np.ndarray]:
    """
    利用 Mid-360 tag 字段剔除低置信度点。

    tag 字段 (uint8):
      bit 0-2: 回波置信度 (0=噪点, 1=低, 2=中, 3=高)
      bit 3-5: 雨/雾/尘/拖尾标记
      bit 6-7: 保留

    策略:
      min_confidence=0 → 只丢 tag==0 (纯噪点)
      min_confidence=1 → 丢 tag 0-1 (默认, 晴天室外)
      min_confidence=2 → 丢 tag 0-2 (大雨/雾天, 只要高置信)

    Args:
        points: (N, 3) [x, y, z]
        tag: (N,) uint8 置信度标签
        min_confidence: 保留的最低置信度级别

    Returns:
        (filtered_points, filtered_tag)
    """
    if tag is None or len(tag) == 0:
        return points, tag

    conf = tag & 0x07  # bit 0-2
    keep = conf >= min_confidence
    removed = (~keep).sum()
    if removed > 0:
        logger.debug(f"tag_filter: removed {removed}/{len(points)} low-confidence points")
    return points[keep], tag[keep]


# ===================================================================
# [1] 姿态补偿 — 俯仰/横滚旋转
# ===================================================================

def compensate_attitude(
    points: np.ndarray,
    pitch_deg: float,
    roll_deg: float,
) -> np.ndarray:
    """
    旋转点云抵消机身俯仰/横滚角。

    为什么: Mid-360 固连在机身上。前飞时飞机低头 15-25°，
           body 系下的"前方 10m"实际是"前下方 10m"。
           不补偿的话前方地面会被误判为障碍。

    旋转: R = Ry(-pitch) × Rx(-roll)
      先绕 x 轴反向旋转横滚，再绕 y 轴反向旋转俯仰。
      结果近似在"水平面"坐标系中。

    注意: 不补偿偏航 — 扇区分仓以机头为 0° 参考，偏航不影响。

    Args:
        points: (N, 3) body 系点云
        pitch_deg: 俯仰角 (度, 前倾为正)
        roll_deg: 横滚角 (度, 右倾为正)

    Returns:
        补偿后的 (N, 3) 点云
    """
    if len(points) == 0:
        return points

    pitch = -pitch_deg * DEG2RAD  # 反向旋转
    roll = -roll_deg * DEG2RAD

    cp, sp = np.cos(pitch), np.sin(pitch)
    cr, sr = np.cos(roll), np.sin(roll)

    # Ry(-pitch)
    x1 = points[:, 0] * cp + points[:, 2] * sp
    y1 = points[:, 1]
    z1 = -points[:, 0] * sp + points[:, 2] * cp

    # Rx(-roll)
    x2 = x1
    y2 = y1 * cr - z1 * sr
    z2 = y1 * sr + z1 * cr

    result = np.column_stack([x2, y2, z2])
    return result


# ===================================================================
# [2] 空间过滤
# ===================================================================

def compute_adaptive_max_range(groundspeed_ms: float) -> float:
    """
    根据速度计算自适应最大探测距离。

    原理:
      刹车距离 ≈ v²/(2a),  a ≈ 3 m/s²
      前瞻距离 = 速度 × 1.5 (50% 规划余量)

    示例:
      5 m/s  → 7.5m  → 取 7.5m
      10 m/s → 15m   → 取 15m
      15 m/s → 22.5m → 取 22.5m

    Args:
        groundspeed_ms: 地速 (m/s)

    Returns:
        自适应 max_range (m), 范围 [5, 40]
    """
    if groundspeed_ms <= 0:
        return 10.0  # 悬停默认
    adaptive = groundspeed_ms * 1.5
    return float(np.clip(adaptive, 5.0, 40.0))


def passthrough_filter(
    points: np.ndarray,
    min_range: float = 0.25,
    max_range: float = 10.0,
    z_min: float = -0.40,
    z_max: float = 1.20,
) -> np.ndarray:
    """
    距离 + 高度裁剪。

    Args:
        points: (N, 3)
        min_range, max_range: 水平距离 (xy) 限制 (m)
        z_min, z_max: 高度限制 (m)

    Returns:
        过滤后的 (M, 3) 点云
    """
    mask = np.isfinite(points).all(axis=1)
    dist_xy = np.linalg.norm(points[:, :2], axis=1)
    mask &= (dist_xy >= min_range) & (dist_xy <= max_range)
    mask &= (points[:, 2] >= z_min) & (points[:, 2] <= z_max)
    return points[mask]


def cropbox_filter(points: np.ndarray, boxes: list[dict]) -> np.ndarray:
    """
    自屏蔽过滤器 — 删除属于机身结构的点。

    多个 CropBox 定义长方体区域，区域内的点被丢弃。
    参数需要通过 rosbag + RViz 标定。

    Args:
        points: (N, 3)
        boxes: [{'min': [x,y,z], 'max': [x,y,z]}, ...]

    Returns:
        过滤后的点云
    """
    if not boxes:
        return points
    keep = np.ones(len(points), dtype=bool)
    for i, box in enumerate(boxes):
        bmin = np.array(box['min'])
        bmax = np.array(box['max'])
        inside = (
            (points[:, 0] >= bmin[0]) & (points[:, 0] <= bmax[0]) &
            (points[:, 1] >= bmin[1]) & (points[:, 1] <= bmax[1]) &
            (points[:, 2] >= bmin[2]) & (points[:, 2] <= bmax[2])
        )
        removed = inside.sum()
        if removed > 0:
            logger.debug(f"cropbox[{i}]: removed {removed} self-points")
        keep &= ~inside
    return points[keep]


# ===================================================================
# [3] 降采样与去噪
# ===================================================================

def voxel_downsample(points: np.ndarray, leaf_size: float = 0.05) -> np.ndarray:
    """体素网格降采样。每个 leaf_size 立方体保留一个点 (取质心)。"""
    if len(points) == 0:
        return points
    voxel_idx = np.floor(points[:, :3] / leaf_size).astype(np.int64)
    _, unique_idx = np.unique(voxel_idx, axis=0, return_index=True)
    return points[unique_idx]


def radius_outlier_filter(
    points: np.ndarray,
    radius: float = 0.15,
    min_neighbors: int = 2,
) -> np.ndarray:
    """
    半径离群点去除。

    如果某点半径 radius 内的邻居 (不含自身) < min_neighbors → 噪声。
    使用 scipy cKDTree (O(N log N)) 如果有 scipy, 否则退化为 O(N²) 暴力搜索。
    """
    n = len(points)
    if n == 0:
        return points
    if n > 10000:
        logger.warning(f"radius_outlier: {n} points, consider stronger voxel first")

    if HAS_SCIPY:
        tree = cKDTree(points[:, :3])
        counts = tree.query_ball_point(points[:, :3], radius, return_length=True)
        keep = np.array([c - 1 >= min_neighbors for c in counts])  # -1 排除自身
    else:
        radius2 = radius * radius
        keep = np.ones(n, dtype=bool)
        for i in range(n):
            diff = points - points[i]
            dist2 = np.sum(diff * diff, axis=1)
            neighbors = int(np.sum(dist2 <= radius2)) - 1
            if neighbors < min_neighbors:
                keep[i] = False

    removed = (~keep).sum()
    if removed > 0:
        logger.debug(f"radius_outlier: removed {removed}/{n} outliers")
    return points[keep]


def statistical_outlier_filter(
    points: np.ndarray, mean_k: int = 16, stddev_mul: float = 1.2,
) -> np.ndarray:
    """
    统计离群点去除 (可选, 默认关闭)。

    每个点找 k 近邻，计算平均距离。
    偏离全局均值 > stddev_mul * 标准差 → 离群点。
    """
    n = len(points)
    if n <= mean_k:
        return points

    if HAS_SCIPY:
        tree = cKDTree(points[:, :3])
        dists, _ = tree.query(points[:, :3], k=mean_k + 1)  # 含自身
        mean_dists = dists[:, 1:].mean(axis=1)  # 去掉自身
    else:
        mean_dists = np.zeros(n)
        for i in range(n):
            diff = points - points[i]
            dist = np.sqrt(np.sum(diff * diff, axis=1))
            dist.sort()
            mean_dists[i] = np.mean(dist[1:mean_k + 1])

    global_mean = float(np.mean(mean_dists))
    global_std = float(np.std(mean_dists))
    threshold = global_mean + stddev_mul * global_std
    keep = mean_dists <= threshold
    logger.debug(f"statistical_outlier: removed {(~keep).sum()}/{n}")
    return points[keep]


# ===================================================================
# [4] 扇区分仓 + 自适应 bin
# ===================================================================

def extract_sectors(
    points: np.ndarray,
    use_percentile: int = 20,
    min_points_per_sector: int = 3,
    adaptive_bins: bool = True,
) -> np.ndarray:
    """
    点云 → 72 扇区距离数组。

    算法:
      1. atan2(-y, x) 计算每个点的方位角
      2. 分入 72 个 5° 扇区
      3. 每扇区: 按自适应/固定 radial bin 从近到远扫描
      4. 取第一个有 ≥min_points 的 bin 的 use_percentile 百分位距离
      5. 点数不足的扇区标记 MAX_DISTANCE_M (无数据 ≠ 爆炸)

    自适应 bin:
      0~0.5m:  0.10m bin (近距精细)
      0.5~3.0m: 0.25m bin (中距标准)
      3.0~10m:  0.50m bin (远距粗)

    固定 bin: 0.25m 统一

    Args:
        points: (N, 3) 已过滤点云
        use_percentile: 距离提取分位数 (0=min, 20=robust)
        min_points_per_sector: 扇区最少点数
        adaptive_bins: 是否使用自适应 bin 宽度

    Returns:
        (72,) 距离数组 (m), MAX_DISTANCE_M = 无数据
    """
    if len(points) == 0:
        return np.full(NUM_SECTORS, MAX_DISTANCE_M, dtype=np.float32)

    # 方位角分仓
    azimuth_deg = np.arctan2(-points[:, 1], points[:, 0]) * RAD2DEG
    azimuth_deg = np.fmod(azimuth_deg + 360.0, 360.0)
    sector_idx = np.round(azimuth_deg / SECTOR_DEG).astype(int) % NUM_SECTORS
    dist_xy = np.linalg.norm(points[:, :2], axis=1)

    distances = np.full(NUM_SECTORS, MAX_DISTANCE_M, dtype=np.float32)

    for s in range(NUM_SECTORS):
        mask = sector_idx == s
        count = int(mask.sum())
        if count < min_points_per_sector:
            continue

        sector_dists = dist_xy[mask]

        if adaptive_bins:
            # 自适应 bin: 近细远粗
            found = False
            for bin_start, bin_width, num_bins in ADAPTIVE_BINS_CFG:
                for bi in range(num_bins):
                    lo = bin_start + bi * bin_width
                    hi = lo + bin_width
                    in_bin = (sector_dists >= lo) & (sector_dists < hi)
                    if int(in_bin.sum()) >= min_points_per_sector:
                        distances[s] = float(np.percentile(sector_dists[in_bin], use_percentile))
                        found = True
                        break
                if found:
                    break
        else:
            # 固定 0.25m bin
            bin_edges = np.arange(0, MAX_DISTANCE_M + 0.25, 0.25)
            for i in range(len(bin_edges) - 1):
                in_bin = (sector_dists >= bin_edges[i]) & (sector_dists < bin_edges[i + 1])
                if int(in_bin.sum()) >= min_points_per_sector:
                    distances[s] = float(np.percentile(sector_dists[in_bin], use_percentile))
                    break

    return distances


# ===================================================================
# [5] 时域滤波 + 扇区空间关联
# ===================================================================

class OccupancyGrid:
    """
    简化极坐标占据网格 (72 扇区 × 40 距离 bin)。

    用途: 扇区空间关联 — 飞机旋转后追踪"旧障碍在新扇区的位置"。
    开销: 72 × 40 × 1byte = 2.88KB, 每帧更新 < 0.1ms。
    """

    def __init__(self, num_bins: int = OCCUPANCY_GRID_BINS):
        self.num_bins = num_bins
        self.bin_width_m = MAX_DISTANCE_M / num_bins  # 默认 0.25m
        self.grid = np.zeros((OCCUPANCY_GRID_SECTORS, num_bins), dtype=np.uint8)

    def update(self, distances_m: np.ndarray):
        """用当前帧距离填充网格。"""
        self.grid.fill(0)
        for s in range(NUM_SECTORS):
            d = distances_m[s]
            if d < MAX_DISTANCE_M:
                b = min(int(d / self.bin_width_m), self.num_bins - 1)
                self.grid[s, b] = 1

    def find_match(
        self, sector: int, distance_m: float, tolerance_bins: int = SPATIAL_MATCH_TOLERANCE
    ) -> Optional[int]:
        """
        在当前帧的 (sector, distance) 附近找上一帧是否有占据。

        Returns:
            匹配的旧扇区号，无匹配返回 None。
        """
        b = int(distance_m / self.bin_width_m)
        for db in range(-tolerance_bins, tolerance_bins + 1):
            search_b = b + db
            if 0 <= search_b < self.num_bins:
                # 检查邻近扇区 (±3 个扇区, 即 ±15°) 是否有旧占据
                for ds in range(-3, 4):
                    search_s = (sector + ds) % OCCUPANCY_GRID_SECTORS
                    if self.grid[search_s, search_b]:
                        return search_s
        return None


class TemporalFilter:
    """
    时域平滑滤波器 + 扇区空间关联。

    策略:
      - 障碍靠近: 立即更新 (α=1.0), 安全优先
      - 障碍远离: 指数平滑 (α=0.4), 防止抖动
      - 连续 clear_frames 帧无数据: 清空该扇区
      - 扇区空间关联: 障碍因为旋转"跳"扇区时做平滑而非立即更新
    """

    def __init__(
        self,
        receding_alpha: float = 0.4,
        clear_frames: int = 3,
        approaching_immediate: bool = True,
        spatial_correlation: bool = True,
    ):
        self.receding_alpha = receding_alpha
        self.clear_frames = clear_frames
        self.approaching_immediate = approaching_immediate
        self.spatial_correlation = spatial_correlation

        self._prev = np.full(NUM_SECTORS, MAX_DISTANCE_M, dtype=np.float32)
        self._miss_counters = np.zeros(NUM_SECTORS, dtype=np.int32)
        self._occupancy = OccupancyGrid() if spatial_correlation else None

    def update(self, new_distances: np.ndarray) -> np.ndarray:
        """输入新一帧距离值，返回平滑后的距离值。"""
        result = np.copy(new_distances)

        for s in range(NUM_SECTORS):
            new_val = new_distances[s]
            prev_val = self._prev[s]

            if new_val >= MAX_DISTANCE_M:
                self._miss_counters[s] += 1
                if self._miss_counters[s] >= self.clear_frames:
                    result[s] = MAX_DISTANCE_M
                    self._prev[s] = MAX_DISTANCE_M
                else:
                    result[s] = prev_val
            else:
                self._miss_counters[s] = 0

                # 扇区空间关联检查
                is_matched_obstacle = False
                if self.spatial_correlation and self._occupancy is not None:
                    matched = self._occupancy.find_match(s, new_val)
                    if matched is not None and self._prev[matched] < MAX_DISTANCE_M:
                        is_matched_obstacle = True

                if new_val < prev_val and self.approaching_immediate:
                    if is_matched_obstacle:
                        # 是旋转跳过来的旧障碍 → 用平滑, 不立即更新
                        old_dist = self._prev[s]
                        matched_dist = self._prev[matched] if matched is not None else prev_val
                        ref = min(old_dist, matched_dist) if old_dist < MAX_DISTANCE_M else matched_dist
                        result[s] = self.receding_alpha * new_val + (1 - self.receding_alpha) * ref
                    else:
                        # 真正的新障碍 → 立即更新
                        result[s] = new_val
                else:
                    # 远离或不变 → 指数平滑
                    result[s] = self.receding_alpha * new_val + (1 - self.receding_alpha) * prev_val

        self._prev = result.copy()
        if self._occupancy is not None:
            self._occupancy.update(new_distances)  # 用原始值更新占据网格

        return result

    def reset(self):
        self._prev = np.full(NUM_SECTORS, MAX_DISTANCE_M, dtype=np.float32)
        self._miss_counters = np.zeros(NUM_SECTORS, dtype=np.int32)
        if self._occupancy is not None:
            self._occupancy = OccupancyGrid()


# ===================================================================
# [6] 角度膨胀
# ===================================================================

def inflate_angles(
    distances: np.ndarray,
    vehicle_radius_m: float = 0.45,
    safety_extra_m: float = 0.25,
    max_inflate_bins: int = 6,
) -> np.ndarray:
    """
    角度膨胀 — 把飞行器物理尺寸考虑进障碍分布。

    算法:
      inflate_angle = atan((vehicle_radius + safety_extra) / distance)
      inflate_bins  = ceil(inflate_angle / 5°), 最大 max_inflate_bins
      对扇区 i 的障碍向两侧各膨胀 inflate_bins 个扇区, 取 min 距离

    max_inflate_bins=6 的原因:
      距离 0.3m, R=0.7m → inflate_angle = 66.8° → 13 bins
      限制到 6 (≈ ±30°), 因为障碍物 30cm 时首要任务是刹车而非绕行

    Args:
        distances: (72,) 距离数组 (m)
        vehicle_radius_m: 飞行器半径 (含旋翼)
        safety_extra_m: 额外安全余量
        max_inflate_bins: 最大膨胀扇区数

    Returns:
        膨胀后的距离数组
    """
    total_radius = vehicle_radius_m + safety_extra_m
    result = distances.copy()

    for i in range(NUM_SECTORS):
        d = distances[i]
        if d >= MAX_DISTANCE_M or d < 0.01:
            continue

        inflate_angle_rad = np.arctan2(total_radius, d)
        inflate_angle_deg = float(np.degrees(inflate_angle_rad))
        inflate_bins = min(
            int(np.ceil(inflate_angle_deg / SECTOR_DEG)),
            max_inflate_bins,
        )

        for offset in range(-inflate_bins, inflate_bins + 1):
            idx = (i + offset) % NUM_SECTORS
            result[idx] = min(result[idx], d)

    return result


# ===================================================================
# 完整管线
# ===================================================================

class AeroHaloPipeline:
    """
    完整避障感知管线, 封装全部 7 个阶段。

    用法:
        pipeline = AeroHaloPipeline.from_config(config_dict)
        pipeline.update_state(FlightState(pitch_deg=15, groundspeed_ms=10))

        # 方式1: 分步调用
        filtered_pts = pipeline.filter(points_xyz, tag_array)
        distances_m = pipeline.process(filtered_pts)

        # 方式2: 一步到位
        distances_m = pipeline.run(points_xyz, tag_array)

        # 转为 MAVLink 格式
        distances_cm = pipeline.distances_to_cm(distances_m)
    """

    def __init__(
        self,
        # Passthrough
        min_range_m: float = 0.25,
        max_range_m: float = 10.0,
        z_min_m: float = -0.40,
        z_max_m: float = 1.20,
        # Self-masking
        self_masks: Optional[list[dict]] = None,
        # Attitude compensation
        attitude_compensation: bool = True,
        attitude_threshold_deg: float = 5.0,
        # Speed adaptive
        speed_adaptive: bool = True,
        # Tag filter
        tag_filter_enable: bool = True,
        tag_min_confidence: int = 1,
        # Voxel
        voxel_enable: bool = True,
        voxel_leaf_m: float = 0.05,
        # Radius outlier
        radius_outlier_enable: bool = True,
        radius_m: float = 0.15,
        min_neighbors: int = 2,
        # Statistical outlier
        statistical_outlier_enable: bool = False,
        mean_k: int = 16,
        stddev_mul: float = 1.2,
        # Sector
        sector_percentile: int = 20,
        sector_min_points: int = 3,
        sector_adaptive_bins: bool = True,
        # Temporal
        temporal_enable: bool = True,
        temporal_alpha: float = 0.4,
        temporal_clear_frames: int = 3,
        temporal_spatial_correlation: bool = True,
        # Inflation
        inflation_enable: bool = True,
        vehicle_radius_m: float = 0.45,
        safety_extra_m: float = 0.25,
        max_inflate_bins: int = 6,
    ):
        # Passthrough
        self.min_range_m = min_range_m
        self.max_range_m_static = max_range_m
        self.z_min_m = z_min_m
        self.z_max_m = z_max_m
        # Self-masking
        self.self_masks = self_masks or []
        # Attitude
        self.attitude_compensation = attitude_compensation
        self.attitude_threshold_deg = attitude_threshold_deg
        # Speed
        self.speed_adaptive = speed_adaptive
        # Tag
        self.tag_filter_enable = tag_filter_enable
        self.tag_min_confidence = tag_min_confidence
        # Voxel
        self.voxel_enable = voxel_enable
        self.voxel_leaf_m = voxel_leaf_m
        # Radius outlier
        self.radius_outlier_enable = radius_outlier_enable
        self.radius_m = radius_m
        self.min_neighbors = min_neighbors
        # Statistical
        self.statistical_outlier_enable = statistical_outlier_enable
        self.mean_k = mean_k
        self.stddev_mul = stddev_mul
        # Sector
        self.sector_percentile = sector_percentile
        self.sector_min_points = sector_min_points
        self.sector_adaptive_bins = sector_adaptive_bins
        # Temporal
        self.temporal_enable = temporal_enable
        # Inflation
        self.inflation_enable = inflation_enable
        self.vehicle_radius_m = vehicle_radius_m
        self.safety_extra_m = safety_extra_m
        self.max_inflate_bins = max_inflate_bins

        # 状态
        self._flight_state = FlightState()
        self._stats = PipelineStats()

        # 时域滤波器
        self._temporal = TemporalFilter(
            receding_alpha=temporal_alpha,
            clear_frames=temporal_clear_frames,
            spatial_correlation=temporal_spatial_correlation,
        ) if temporal_enable else None

    # ---- 工厂方法 ----

    @classmethod
    def from_config(cls, config: dict) -> "AeroHaloPipeline":
        """从 YAML 配置字典创建管线。"""
        rf = config.get('range_filter', {})
        hf = config.get('height_filter', {})
        vf = config.get('voxel_filter', {})
        ro = config.get('radius_outlier', {})
        so = config.get('statistical_outlier', {})
        sc = config.get('sector', {})
        tf = config.get('temporal_filter', {})
        inf = config.get('inflation', {})
        at = config.get('attitude_compensation', {})
        sa = config.get('speed_adaptive', {})
        tg = config.get('tag_filter', {})

        # self_masks: YAML 中的命名列表 → dict 列表
        masks = list(config.get('self_masks', {}).values())

        return cls(
            min_range_m=rf.get('min_range_m', 0.25),
            max_range_m=rf.get('max_range_m', 10.0),
            z_min_m=hf.get('z_min_m', -0.40),
            z_max_m=hf.get('z_max_m', 1.20),
            self_masks=masks,
            attitude_compensation=at.get('enable', True),
            attitude_threshold_deg=at.get('max_pitch_deg', 5.0),
            speed_adaptive=sa.get('enable', True),
            tag_filter_enable=tg.get('enable', True),
            tag_min_confidence=tg.get('min_confidence', 1),
            voxel_enable=vf.get('enable', True),
            voxel_leaf_m=vf.get('leaf_size_m', 0.05),
            radius_outlier_enable=ro.get('enable', True),
            radius_m=ro.get('radius_m', 0.15),
            min_neighbors=ro.get('min_neighbors', 2),
            statistical_outlier_enable=so.get('enable', False),
            mean_k=so.get('mean_k', 16),
            stddev_mul=so.get('stddev_mul', 1.2),
            sector_percentile=sc.get('percentile', 20),
            sector_min_points=sc.get('min_points', 3),
            sector_adaptive_bins=sc.get('adaptive_bins', True),
            temporal_enable=tf.get('enable', True),
            temporal_alpha=tf.get('receding_alpha', 0.4),
            temporal_clear_frames=tf.get('clear_frames', 3),
            temporal_spatial_correlation=True,
            inflation_enable=inf.get('enable', True),
            vehicle_radius_m=inf.get('vehicle_radius_m', 0.45),
            safety_extra_m=inf.get('safety_extra_m', 0.25),
            max_inflate_bins=inf.get('max_inflate_bins', 6),
        )

    # ---- 状态更新 ----

    def update_state(self, state: FlightState):
        """从 MAVLink 更新实时状态 (每帧调用)。"""
        self._flight_state = state

    @property
    def stats(self) -> PipelineStats:
        return self._stats

    @property
    def current_max_range(self) -> float:
        """当前帧的有效 max_range (静态或自适应)。"""
        if self.speed_adaptive and self._flight_state.groundspeed_ms > 0:
            return compute_adaptive_max_range(self._flight_state.groundspeed_ms)
        return self.max_range_m_static

    # ---- 处理 ----

    def filter(self, points: np.ndarray, tag: Optional[np.ndarray] = None) -> np.ndarray:
        """
        空间过滤: 置信度 → 姿态补偿 → 距离/高度 → CropBox → Voxel → Outlier。

        Args:
            points: (N, 3) body 系原始点云
            tag: (N,) 可选的置信度标签

        Returns:
            过滤后的 (M, 3) 点云
        """
        self._stats = PipelineStats(raw_points=len(points))

        if len(points) == 0:
            return points

        # [0] 置信度过滤
        if self.tag_filter_enable and tag is not None and len(tag) > 0:
            points, tag = filter_by_confidence(points, tag, self.tag_min_confidence)
            self._stats.tag_filtered = self._stats.raw_points - len(points)

        # [1] 姿态补偿
        if (self.attitude_compensation and
                self._flight_state.has_significant_attitude(self.attitude_threshold_deg)):
            points = compensate_attitude(
                points,
                self._flight_state.pitch_deg,
                self._flight_state.roll_deg,
            )
            self._stats.attitude_compensated = True

        # [2a] 距离 + 高度裁剪 (使用自适应 max_range)
        points = passthrough_filter(
            points,
            min_range=self.min_range_m,
            max_range=self.current_max_range,
            z_min=self.z_min_m,
            z_max=self.z_max_m,
        )

        # [2b] 自屏蔽
        if self.self_masks:
            points = cropbox_filter(points, self.self_masks)

        # [3a] 体素降采样
        if self.voxel_enable:
            points = voxel_downsample(points, leaf_size=self.voxel_leaf_m)

        # [3b] 半径离群点
        if self.radius_outlier_enable:
            points = radius_outlier_filter(points, self.radius_m, self.min_neighbors)

        # [3c] 统计离群点 (默认关闭)
        if self.statistical_outlier_enable:
            points = statistical_outlier_filter(points, self.mean_k, self.stddev_mul)

        self._stats.filtered_points = len(points)
        return points

    def process(self, filtered_points: np.ndarray) -> np.ndarray:
        """
        扇区分仓 + 时域滤波 + 角度膨胀。

        Args:
            filtered_points: (M, 3) 已过滤点云

        Returns:
            (72,) 扇区距离 (m)
        """
        # [4] 扇区分仓
        distances = extract_sectors(
            filtered_points,
            use_percentile=self.sector_percentile,
            min_points_per_sector=self.sector_min_points,
            adaptive_bins=self.sector_adaptive_bins,
        )

        # [5] 时域滤波
        if self.temporal_enable and self._temporal is not None:
            distances = self._temporal.update(distances)

        # [6] 角度膨胀
        if self.inflation_enable:
            distances = inflate_angles(
                distances,
                vehicle_radius_m=self.vehicle_radius_m,
                safety_extra_m=self.safety_extra_m,
                max_inflate_bins=self.max_inflate_bins,
            )

        self._stats.sectors_with_obstacle = int((distances < MAX_DISTANCE_M).sum())
        return distances

    def run(self, points: np.ndarray, tag: Optional[np.ndarray] = None) -> np.ndarray:
        """一站到底: 过滤 + 分仓。"""
        filtered = self.filter(points, tag)
        return self.process(filtered)

    def reset(self):
        """重置时域滤波器。"""
        if self._temporal is not None:
            self._temporal.reset()

    @staticmethod
    def distances_to_cm(distances_m: np.ndarray) -> np.ndarray:
        """距离 (m) → OBSTACLE_DISTANCE uint16[72] (cm)。"""
        result = np.full(NUM_SECTORS, INVALID_CM, dtype=np.uint16)
        valid = distances_m < MAX_DISTANCE_M
        result[valid] = (distances_m[valid] * 100).clip(0, 65534).astype(np.uint16)
        return result
