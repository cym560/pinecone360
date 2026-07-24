"""
planner_node.py — 全局路径规划节点

订阅:
  /aerohalo/distances  (Float32MultiArray[72]) — 障碍距离 (m), 10Hz
  /aerohalo/position   (Float32MultiArray[4])  — [lat, lon, alt_msl, heading_deg], 10Hz
  /aerohalo/goal       (Float32MultiArray[3])  — [lat, lon, alt_msl] 目标位置

发布:
  /aerohalo/guided_target  (Float32MultiArray[4]) — [lat, lon, alt, type_mask]
  /aerohalo/planner_status (String)               — 规划器状态

状态机:
  IDLE → (收到goal) → PLANNING → (路径算出) → EXECUTING
  EXECUTING → (路径被阻断) → REPLAN → PLANNING
  EXECUTING → (到达goal) → IDLE
  任意状态 → (收到新goal) → PLANNING
"""

import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, String

from aerohalo360.grid_map import GridMap
from aerohalo360.astar_planner import AStarPlanner
from aerohalo360.pipeline import NUM_SECTORS, MAX_DISTANCE_M


# ── 默认参数 ──
REPLAN_CHECK_INTERVAL_S = 1.0    # 路径阻断检查间隔
WAYPOINT_ACCEPT_RADIUS_M = 3.0   # 航点到达判定半径
GOAL_ACCEPT_RADIUS_M = 5.0       # 最终目标到达判定半径
WAYPOINT_TIMEOUT_S = 30.0        # 单航点超时 → 重规划
MIN_GPS_FIX = 3                  # 最小 GPS fix 类型 (3=3D)
GUIDED_TYPE_MASK = 447           # POSITION only (ignore vel/accel/yaw/yawrate)

# GUIDED 发送频率限制
GUIDED_RATE_HZ = 5.0
GUIDED_PERIOD_S = 1.0 / GUIDED_RATE_HZ


class PlannerState:
    IDLE = "IDLE"
    PLANNING = "PLANNING"
    EXECUTING = "EXECUTING"
    REPLAN = "REPLAN"


class PlannerNode(Node):
    """全局路径规划节点。"""

    def __init__(self):
        super().__init__('aerohalo_planner')

        self._grid = GridMap()
        self._planner = AStarPlanner(self._grid)

        # 状态
        self._state = PlannerState.IDLE
        self._goal_lat: float | None = None
        self._goal_lon: float | None = None
        self._goal_alt: float | None = None
        self._waypoints: list[tuple[float, float]] = []
        self._waypoint_idx = 0
        self._current_lat = 0.0
        self._current_lon = 0.0
        self._current_alt = 0.0
        self._current_heading = 0.0
        self._gps_fix = 0
        self._last_replan_check = 0.0
        self._last_guided_send = 0.0
        self._waypoint_start_time = 0.0

        # ── 订阅 ──
        self._dist_sub = self.create_subscription(
            Float32MultiArray, '/aerohalo/distances',
            self._on_distances, 10)

        self._pos_sub = self.create_subscription(
            Float32MultiArray, '/aerohalo/position',
            self._on_position, 10)

        self._goal_sub = self.create_subscription(
            Float32MultiArray, '/aerohalo/goal',
            self._on_goal, 10)

        # ── 发布 ──
        self._guided_pub = self.create_publisher(
            Float32MultiArray, '/aerohalo/guided_target', 10)

        self._status_pub = self.create_publisher(
            String, '/aerohalo/planner_status', 10)

        # ── 定时器 ──
        self._replan_timer = self.create_timer(REPLAN_CHECK_INTERVAL_S, self._on_replan_check)
        self._decay_timer = self.create_timer(2.0, self._on_decay)

        self.get_logger().info("AeroHalo360 PlannerNode started (state=IDLE)")
        self._publish_status("READY")

    # ── 回调 ──

    def _on_distances(self, msg: Float32MultiArray):
        """更新栅格地图。"""
        if not self._current_lat or self._gps_fix < MIN_GPS_FIX:
            return  # GPS 不可用时不更新地图

        dists = msg.data
        if len(dists) < NUM_SECTORS:
            return

        self._grid.update(
            dists, self._current_lat, self._current_lon, self._current_heading)

    def _on_position(self, msg: Float32MultiArray):
        """更新当前位置。"""
        if len(msg.data) >= 4:
            self._current_lat = msg.data[0]
            self._current_lon = msg.data[1]
            self._current_alt = msg.data[2]
            self._current_heading = msg.data[3]

    def _on_goal(self, msg: Float32MultiArray):
        """收到新目标 → 开始规划。"""
        if len(msg.data) < 2:
            self.get_logger().warn("Invalid goal: need at least [lat, lon]")
            return

        self._goal_lat = float(msg.data[0])
        self._goal_lon = float(msg.data[1])
        self._goal_alt = float(msg.data[2]) if len(msg.data) >= 3 else self._current_alt

        self.get_logger().info(
            f"New goal: ({self._goal_lat:.6f}, {self._goal_lon:.6f}, alt={self._goal_alt:.1f})")
        self._start_planning()

    def _on_replan_check(self):
        """定期检查路径是否被阻断。"""
        if self._state != PlannerState.EXECUTING:
            return
        if not self._waypoints or self._waypoint_idx >= len(self._waypoints):
            return
        if self._gps_fix < MIN_GPS_FIX:
            return

        # 检查当前航点是否超时
        elapsed = time.time() - self._waypoint_start_time
        if elapsed > WAYPOINT_TIMEOUT_S:
            self.get_logger().warn(
                f"Waypoint {self._waypoint_idx} timeout ({elapsed:.1f}s), replanning")
            self._state = PlannerState.REPLAN
            self._start_planning()
            return

        # 检查路径段是否被新障碍阻断
        if self._path_blocked():
            self.get_logger().info("Path blocked by new obstacle, replanning")
            self._state = PlannerState.REPLAN
            self._start_planning()

    def _on_decay(self):
        """定期衰减旧障碍。"""
        self._grid.decay_old()

    # ── 规划 ──

    def _start_planning(self):
        """触发 A* 规划。"""
        if self._gps_fix < MIN_GPS_FIX:
            self.get_logger().warn("GPS fix insufficient, cannot plan")
            self._publish_status("ERROR: NO_GPS")
            return

        if self._goal_lat is None or self._goal_lon is None:
            return

        self._state = PlannerState.PLANNING
        self._publish_status("PLANNING")

        waypoints = self._planner.plan(
            self._current_lat, self._current_lon,
            self._goal_lat, self._goal_lon)

        if waypoints and len(waypoints) >= 2:
            self._waypoints = waypoints
            self._waypoint_idx = 1  # 跳过第0个 (当前位置)
            self._state = PlannerState.EXECUTING
            self._waypoint_start_time = time.time()
            self.get_logger().info(
                f"Path found: {len(waypoints)} waypoints, "
                f"next=({waypoints[1][0]:.6f}, {waypoints[1][1]:.6f})")
            self._publish_status(f"EXECUTING {len(waypoints)} WP")
            self._send_next_waypoint()
        else:
            self.get_logger().error("A* returned no path")
            self._state = PlannerState.IDLE
            self._publish_status("ERROR: NO_PATH")

    # ── 路径执行 ──

    def _send_next_waypoint(self):
        """发送下一个航点到 /aerohalo/guided_target。"""
        now = time.time()
        if now - self._last_guided_send < GUIDED_PERIOD_S:
            return  # 频率限制

        if self._waypoint_idx >= len(self._waypoints):
            return

        lat, lon = self._waypoints[self._waypoint_idx]
        alt = self._goal_alt if self._goal_alt else self._current_alt

        msg = Float32MultiArray()
        msg.data = [float(lat), float(lon), float(alt), float(GUIDED_TYPE_MASK)]
        self._guided_pub.publish(msg)
        self._last_guided_send = now

    def _check_waypoint_arrival(self) -> bool:
        """检查是否到达当前航点。"""
        if self._waypoint_idx >= len(self._waypoints):
            return False

        wp_lat, wp_lon = self._waypoints[self._waypoint_idx]

        # 近似距离 (平面, 小范围内足够)
        dlat_m = (wp_lat - self._current_lat) * 111320.0
        dlon_m = (wp_lon - self._current_lon) * 111320.0 * 0.866  # cos(30°)
        dist_m = (dlat_m * dlat_m + dlon_m * dlon_m) ** 0.5

        return dist_m < WAYPOINT_ACCEPT_RADIUS_M

    def _check_goal_arrival(self) -> bool:
        """检查是否到达最终目标。"""
        if self._goal_lat is None or self._goal_lon is None:
            return False

        dlat_m = (self._goal_lat - self._current_lat) * 111320.0
        dlon_m = (self._goal_lon - self._current_lon) * 111320.0 * 0.866
        dist_m = (dlat_m * dlat_m + dlon_m * dlon_m) ** 0.5

        return dist_m < GOAL_ACCEPT_RADIUS_M

    def _path_blocked(self) -> bool:
        """检查从当前位置到目标之间是否有路径段被新障碍阻断。"""
        if self._waypoint_idx >= len(self._waypoints):
            return False

        # 检查当前到下一个航点之间
        wp = self._waypoints[self._waypoint_idx]
        r0, c0 = self._grid.world_to_grid(self._current_lat, self._current_lon)
        r1, c1 = self._grid.world_to_grid(wp[0], wp[1])

        # Bresenham 逐点检查
        dr = abs(r1 - r0)
        dc = abs(c1 - c0)
        if dr == 0 and dc == 0:
            return False

        steps = max(dr, dc)
        for i in range(steps + 1):
            t = i / steps if steps > 0 else 0
            r = int(round(r0 + t * (r1 - r0)))
            c = int(round(c0 + t * (c1 - c0)))
            if self._grid.is_occupied(r, c):
                return True

        return False

    def _publish_status(self, text: str):
        msg = String()
        msg.data = text
        self._status_pub.publish(msg)

    # ── 主更新 (在 spin 期间由 timer 驱动) ──

    def tick(self):
        """每周期调用 (通过 timer, 10Hz)。"""
        if self._state == PlannerState.EXECUTING:
            # 检查到达目标
            if self._check_goal_arrival():
                self.get_logger().info("Goal reached!")
                self._state = PlannerState.IDLE
                self._publish_status("GOAL_REACHED")
                return

            # 检查到达当前航点
            if self._check_waypoint_arrival():
                self._waypoint_idx += 1
                self._waypoint_start_time = time.time()
                if self._waypoint_idx >= len(self._waypoints):
                    # 所有航点完成但没到目标 → 可能需要重规划
                    if not self._check_goal_arrival():
                        self._state = PlannerState.REPLAN
                        self._start_planning()
                    return
                self.get_logger().debug(f"Waypoint {self._waypoint_idx}/{len(self._waypoints)}")

            # 发送当前航点
            self._send_next_waypoint()


def main(args=None):
    rclpy.init(args=args)
    node = PlannerNode()

    # 10Hz 执行循环
    node.create_timer(0.1, node.tick)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
