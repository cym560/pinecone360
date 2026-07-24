"""
AeroHalo360 管线独立测试 — 不依赖 ROS 2, Windows/Linux 均可运行。

用法:
  cd D:/Pythontest/songguo360
  python test/test_pipeline.py

测试内容:
  1. 生成模拟点云 (圆柱面 + 障碍物 + 噪声)
  2. 运行完整管线
  3. 验证障碍物在预期扇区被检测到
  4. 测试姿态补偿
  5. 测试速度自适应 max_range
  6. 测试时域滤波
  7. 测试角度膨胀
"""

import sys
import os
import time

# 添加父目录到 path
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np

from aerohalo360.pipeline import (
    AeroHaloPipeline,
    FlightState,
    NUM_SECTORS,
    SECTOR_DEG,
    MAX_DISTANCE_M,
    INVALID_CM,
)


# ── 测试数据生成 ──

def generate_synthetic_cloud(
    num_points: int = 5000,
    obstacle_distance: float = 3.0,
    obstacle_azimuth_deg: float = 45.0,
    obstacle_width_deg: float = 10.0,
    obstacle_noise: float = 0.05,
    background_noise_ratio: float = 0.02,
) -> np.ndarray:
    """
    生成模拟点云: 圆柱面背景 + 一个障碍物块。

    模拟 Mid-360 在开阔场地的扫描:
      - 360° 均匀分布的点 (圆柱面)
      - 一个矩形障碍物在指定方位

    Args:
        num_points: 总点数
        obstacle_distance: 障碍物距离 (m)
        obstacle_azimuth_deg: 障碍物中心方位角
        obstacle_width_deg: 障碍物宽度 (度)
        obstacle_noise: 障碍物点的噪声 (m)
        background_noise_ratio: 背景噪声比例

    Returns:
        (N, 3) 点云 [x, y, z]
    """
    np.random.seed(42)

    # 背景: 圆柱面 (随机方位, 随机距离 5-10m)
    n_bg = int(num_points * (1 - background_noise_ratio * 0.5))
    bg_azimuth = np.random.uniform(0, 360, n_bg)
    bg_distance = np.random.uniform(5.0, 9.5, n_bg)
    bg_z = np.random.uniform(-0.2, 0.8, n_bg)

    bg_x = bg_distance * np.cos(np.radians(bg_azimuth))
    bg_y = -bg_distance * np.sin(np.radians(bg_azimuth))  # atan2(-y, x) 约定
    bg_points = np.column_stack([bg_x, bg_y, bg_z])

    # 障碍物: 在指定方位的一块密集点
    n_obs = int(num_points * 0.15)
    obs_azimuth = np.random.uniform(
        obstacle_azimuth_deg - obstacle_width_deg / 2,
        obstacle_azimuth_deg + obstacle_width_deg / 2,
        n_obs,
    )
    obs_distance = np.random.normal(obstacle_distance, obstacle_noise, n_obs)
    obs_distance = np.clip(obs_distance, 0.3, 10.0)
    obs_z = np.random.uniform(0.0, 1.0, n_obs)

    obs_x = obs_distance * np.cos(np.radians(obs_azimuth))
    obs_y = -obs_distance * np.sin(np.radians(obs_azimuth))
    obs_points = np.column_stack([obs_x, obs_y, obs_z])

    # 合并
    all_points = np.vstack([bg_points, obs_points])

    # 少量随机噪声
    n_noise = int(num_points * background_noise_ratio)
    noise_points = np.random.uniform(-10, 10, (n_noise, 3))
    all_points = np.vstack([all_points, noise_points])

    # 打乱顺序
    np.random.shuffle(all_points)
    return all_points[:num_points]


# ── 测试用例 ──

def test_basic_pipeline():
    """测试 1: 基本管线 — 检测障碍物。"""
    print("\n" + "=" * 60)
    print("测试 1: 基本管线 — 障碍物检测")
    print("=" * 60)

    target_az = 45.0  # 障碍物方位角
    target_dist = 3.0  # 障碍物距离

    # 在 45° 方向 3m 处放一个障碍物
    points = generate_synthetic_cloud(
        num_points=5000,
        obstacle_distance=target_dist,
        obstacle_azimuth_deg=target_az,
        obstacle_width_deg=10.0,
    )
    print(f"生成点云: {len(points)} 个点")

    pipeline = AeroHaloPipeline()
    t0 = time.perf_counter()
    filtered = pipeline.filter(points)
    distances = pipeline.process(filtered)
    elapsed = (time.perf_counter() - t0) * 1000

    print(f"过滤后: {pipeline.stats.filtered_points} 个点")
    print(f"处理时间: {elapsed:.1f} ms")

    # 验证障碍物在 45° ± 10° 附近被检测到
    obs_sector = int(round(target_az / SECTOR_DEG)) % NUM_SECTORS
    detected = False
    detected_sectors = []
    for s in range(NUM_SECTORS):
        if distances[s] < MAX_DISTANCE_M:
            detected_sectors.append((s, distances[s]))

    print(f"检测到障碍的扇区数: {len(detected_sectors)}")
    for s, d in detected_sectors[:10]:
        az = s * SECTOR_DEG
        print(f"  扇区 {s:2d} ({az:5.1f} deg): {d:.2f} m")

    # 检查目标扇区附近是否有检测
    for s in range(obs_sector - 4, obs_sector + 5):
        si = s % NUM_SECTORS
        if distances[si] < MAX_DISTANCE_M:
            if abs(distances[si] - target_dist) < 1.0:
                detected = True
                break

    if detected:
        print(f"\nOK: 障碍物在 {target_az} deg 附近被正确检测")
    else:
        print(f"\nFAIL: 障碍物未被检测到 (可能参数需要调整)")

    return detected


def test_attitude_compensation():
    """测试 2: 姿态补偿 — 俯仰 20° 时点云应被旋转。"""
    print("\n" + "=" * 60)
    print("测试 2: 姿态补偿 — 俯仰 20°")
    print("=" * 60)

    # 生成正前方的点 (0° 方向, 距离 5m)
    points = np.array([
        [5.0, 0.0, 0.0],    # 正前方 5m, 高度 0
        [5.0, 0.0, 0.5],    # 正前方 5m, 高度 0.5m
        [0.0, 5.0, 0.0],    # 正左方 5m
    ], dtype=np.float32)

    # 模拟俯仰 20° — 关闭 outlier (测试点太少会被误删)
    pipeline = AeroHaloPipeline(
        attitude_compensation=True,
        radius_outlier_enable=False,
    )
    pipeline.update_state(FlightState(pitch_deg=20.0, roll_deg=0.0))

    filtered = pipeline.filter(points)
    print(f"俯仰 20° 前: {points}")
    print(f"俯仰 20° 后: {filtered}")

    # 俯仰补偿: 前方点绕 y 轴反向旋转 → z 升高
    # (5,0,0) → z≈1.71m > z_max(1.2) → 被高度过滤剔除 ✓
    # (5,0,0.5) → z≈2.18m > z_max → 被剔除 ✓
    # (0,5,0) → z=0 → 保留 ✓ (侧方不受俯仰影响)

    stats = pipeline.stats
    print(f"姿态补偿已应用: {stats.attitude_compensated}")
    print(f"过滤后点数: {len(filtered)} (预期 1 — 仅侧方点)")

    if stats.attitude_compensated and len(filtered) == 1:
        print("OK: 姿态补偿正确 — 前方点被旋转后由高度过滤剔除")
        return True

    # 另一种验证: 不用高度过滤, 直接比较 z 变化
    pipeline2 = AeroHaloPipeline(
        attitude_compensation=True,
        radius_outlier_enable=False,
        z_min_m=-10, z_max_m=10,  # 放宽高度限制
    )
    pipeline2.update_state(FlightState(pitch_deg=20.0, roll_deg=0.0))
    f2 = pipeline2.filter(points)
    if len(f2) >= 3:
        z_change_0 = f2[0, 2] - points[0, 2]  # (5,0,0) z 应升高
        z_change_2 = f2[2, 2] - points[2, 2]  # (0,5,0) z 不变
        print(f"放宽高度后: z变化[0]={z_change_0:.3f}m (预期>0), z变化[2]={z_change_2:.3f}m (预期≈0)")
        if z_change_0 > 0.5 and abs(z_change_2) < 0.01:
            print("OK: 姿态补偿生效 (前方点 z 升高, 侧方点 z 不变)")
            return True

    print("FAIL: 姿态补偿行为异常")
    return False


def test_speed_adaptive_range():
    """测试 3: 速度自适应。"""
    print("\n" + "=" * 60)
    print("测试 3: 速度自适应 max_range")
    print("=" * 60)

    pipeline = AeroHaloPipeline(speed_adaptive=True, max_range_m=10.0)

    # 悬停
    pipeline.update_state(FlightState(groundspeed_ms=0))
    r0 = pipeline.current_max_range
    print(f"悬停: max_range = {r0:.1f}m (预期 10.0)")

    # 5 m/s
    pipeline.update_state(FlightState(groundspeed_ms=5))
    r5 = pipeline.current_max_range
    print(f"5 m/s: max_range = {r5:.1f}m (预期 7.5)")

    # 15 m/s
    pipeline.update_state(FlightState(groundspeed_ms=15))
    r15 = pipeline.current_max_range
    print(f"15 m/s: max_range = {r15:.1f}m (预期 22.5)")

    if r0 == 10.0 and 7.0 < r5 < 8.0 and 22.0 < r15 < 23.0:
        print("OK: 速度自适应正确")
        return True
    print("FAIL: 速度自适应有误差")
    return False


def test_temporal_filter():
    """测试 4: 时域滤波 — 靠近立即, 远离平滑。"""
    print("\n" + "=" * 60)
    print("测试 4: 时域滤波 — 靠近立即 / 远离平滑")
    print("=" * 60)

    from aerohalo360.pipeline import TemporalFilter

    tf = TemporalFilter(receding_alpha=0.4, clear_frames=3,
                        spatial_correlation=False)

    # 初始: 无障碍
    d0 = np.full(72, MAX_DISTANCE_M, dtype=np.float32)
    tf.update(d0)

    # 障碍突然出现 (靠近)
    d1 = d0.copy()
    d1[0] = 3.0  # 正前方 3m
    r1 = tf.update(d1)
    print(f"障碍出现: 扇区0 = {r1[0]:.1f}m (预期 3.0, 立即更新)")

    # 障碍远离
    d2 = d0.copy()
    d2[0] = 6.0  # 移到 6m
    r2 = tf.update(d2)
    print(f"障碍远离: 扇区0 = {r2[0]:.1f}m (预期 0.4×6 + 0.6×3 = 4.2)")

    # 障碍消失
    d3 = d0.copy()
    for _ in range(4):
        r3 = tf.update(d3)
    print(f"障碍消失(4帧后): 扇区0 = {r3[0]:.1f}m (预期 10.0)")

    ok = (abs(r1[0] - 3.0) < 0.1 and
          abs(r2[0] - 4.2) < 0.2 and
          abs(r3[0] - MAX_DISTANCE_M) < 0.1)

    if ok:
        print("OK: 时域滤波行为正确")
    else:
        print("FAIL: 时域滤波行为异常")
    return ok


def test_angle_inflation():
    """测试 5: 角度膨胀。"""
    print("\n" + "=" * 60)
    print("测试 5: 角度膨胀")
    print("=" * 60)

    from aerohalo360.pipeline import inflate_angles

    distances = np.full(NUM_SECTORS, MAX_DISTANCE_M, dtype=np.float32)
    distances[10] = 2.0  # 扇区 10 有障碍 @ 2m

    inflated = inflate_angles(
        distances,
        vehicle_radius_m=0.45,
        safety_extra_m=0.25,
        max_inflate_bins=6,
    )

    # inflate_angle = atan(0.7/2.0) = 19.3° → 4 bins
    affected = []
    for s in range(NUM_SECTORS):
        if inflated[s] < MAX_DISTANCE_M and s != 10:
            affected.append(s)

    print(f"原始障碍: 扇区 10 @ 2m")
    print(f"膨胀后影响扇区: {affected}")
    print(f"预期: 扇区 6-14 (共 9 个扇区)")

    if len(affected) >= 6:  # 至少向两侧膨胀
        print("OK: 角度膨胀正确")
        return True
    print("FAIL: 角度膨胀可能异常")
    return False


def test_distances_to_cm():
    """测试 6: 距离转 MAVLink 格式。"""
    print("\n" + "=" * 60)
    print("测试 6: 距离 → OBSTACLE_DISTANCE (cm)")
    print("=" * 60)

    distances = np.full(NUM_SECTORS, MAX_DISTANCE_M, dtype=np.float32)
    distances[0] = 2.5
    distances[10] = 5.0
    distances[20] = 9.9

    cm = AeroHaloPipeline.distances_to_cm(distances)

    print(f"2.5m → {cm[0]} cm (预期 250)")
    print(f"5.0m → {cm[10]} cm (预期 500)")
    print(f"9.9m → {cm[20]} cm (预期 990)")
    print(f"无障碍扇区 → {cm[1]} (预期 {INVALID_CM})")

    ok = (cm[0] == 250 and cm[10] == 500 and
          cm[1] == INVALID_CM)
    if ok:
        print("OK: 格式转换正确")
    else:
        print("FAIL: 格式转换有误")
    return ok


# ── 主测试入口 ──

def main():
    print("AeroHalo360 管线独立测试")
    print(f"Python: {sys.version}")
    print(f"NumPy: {np.__version__}")

    results = []

    results.append(("基本管线", test_basic_pipeline()))
    results.append(("姿态补偿", test_attitude_compensation()))
    results.append(("速度自适应", test_speed_adaptive_range()))
    results.append(("时域滤波", test_temporal_filter()))
    results.append(("角度膨胀", test_angle_inflation()))
    results.append(("MAVLink格式", test_distances_to_cm()))

    # 汇总
    print("\n" + "=" * 60)
    print("测试结果汇总")
    print("=" * 60)
    passed = 0
    for name, ok in results:
        status = "PASS" if ok else "FAIL"
        print(f"  {status} — {name}")
        if ok:
            passed += 1

    print(f"\n{passed}/{len(results)} 测试通过")

    if passed == len(results):
        print("全部测试通过!")
        return 0
    else:
        print("部分测试失败, 请检查")
        return 1


if __name__ == '__main__':
    sys.exit(main())
