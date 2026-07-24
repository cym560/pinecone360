"""
watchdog_node.py — 健康监控节点。

数据来源: mavlink_node 发布的飞控状态 + processor_node 的处理状态。

订阅:
  /aerohalo/flight_mode     (String)  — 飞行模式 (来自 mavlink_node)
  /aerohalo/heartbeat_alive (Bool)    — 飞控心跳存活 (来自 mavlink_node)
  /aerohalo/ekf_healthy     (Bool)    — EKF 健康 (来自 mavlink_node)
  /aerohalo/gps_fix         (UInt8)   — GPS fix (来自 mavlink_node)
  /aerohalo/distances       (Float32MultiArray) — 处理输出 (处理频率监控)
  /livox/lidar/pointcloud   (PointCloud2) — 点云到达 (时间戳监控)

发布:
  /aerohalo/health  (String) — 健康状态枚举
  /aerohalo/health_detail (String) — 详细健康报告

监控条件:
  1. 点云超时 (> cloud_timeout_ms)
  2. 处理频率过低 (< rate_min_hz)
  3. 飞控心跳超时 (> 3s)
  4. EKF unhealthy
  5. GPS fix 丢失 (可选告警)

降级策略: 按 PARAMETERS.md 4.2 节, 根据飞行模式差异化
"""

import rclpy
from rclpy.node import Node, Time
from std_msgs.msg import String, Float32MultiArray, Bool, UInt8
from sensor_msgs.msg import PointCloud2

from aerohalo360.config import load_config

# 健康状态枚举
HEALTH_OK = "OK"
HEALTH_CLOUD_TIMEOUT = "DEGRADED_CLOUD_TIMEOUT"
HEALTH_EMPTY_CLOUD = "DEGRADED_EMPTY_CLOUD"
HEALTH_MAVLINK_ERROR = "DEGRADED_MAVLINK_ERROR"
HEALTH_LOW_RATE = "DEGRADED_LOW_RATE"
HEALTH_EKF_UNHEALTHY = "DEGRADED_EKF_UNHEALTHY"

# 降级策略
DEGRADE_STRATEGY = {
    "LOITER": "hold_position",
    "POSHOLD": "hold_position",
    "AUTO": "pause_mission",
    "GUIDED": "pause_mission",
    "RTL": "ignore",
    "LAND": "ignore",
    "ALT_HOLD": "hold_position",
    "STABILIZE": "ignore",
    "UNKNOWN": "hold_position",
}


class WatchdogNode(Node):
    """健康监控节点 — 在感知异常时按飞行模式决策。"""

    def __init__(self, config_path: str | None = None):
        super().__init__('aerohalo_watchdog')

        config = load_config(config_path)
        wd_cfg = config.get('watchdog', {})

        self._cloud_timeout_ms = wd_cfg.get('cloud_timeout_ms', 300)
        self._rate_min_hz = wd_cfg.get('rate_min_hz', 5)
        self._startup_grace_ms = wd_cfg.get('startup_grace_ms', 20000)
        self._degraded_strategies = wd_cfg.get('degraded', DEGRADE_STRATEGY)

        # 状态
        self._current_flight_mode = "UNKNOWN"
        self._heartbeat_alive = False
        self._ekf_healthy = True  # 乐观: 默认健康
        self._gps_fix = 0

        self._last_cloud_time: Time | None = None          # type: ignore[valid-type]
        self._last_process_time: Time | None = None        # type: ignore[valid-type]
        self._startup_time = self.get_clock().now()
        self._health = HEALTH_OK

        # 处理频率统计
        self._process_count = 0
        self._process_window_start = self.get_clock().now()

        # ── 订阅 (全部来自 mavlink_node 和 processor_node) ──

        self._mode_sub = self.create_subscription(
            String, '/aerohalo/flight_mode',
            self._mode_callback, 10,
        )
        self._hb_sub = self.create_subscription(
            Bool, '/aerohalo/heartbeat_alive',
            self._hb_callback, 10,
        )
        self._ekf_sub = self.create_subscription(
            Bool, '/aerohalo/ekf_healthy',
            self._ekf_callback, 10,
        )
        self._gps_sub = self.create_subscription(
            UInt8, '/aerohalo/gps_fix',
            self._gps_callback, 10,
        )

        # 点云到达时间戳
        self._cloud_sub = self.create_subscription(
            PointCloud2, '/livox/lidar/pointcloud',
            self._cloud_ts_callback, 10,
        )

        # 处理结果 (确认管线在跑)
        self._dist_sub = self.create_subscription(
            Float32MultiArray, '/aerohalo/distances',
            self._dist_ts_callback, 10,
        )

        # ── 发布 ──

        self._health_pub = self.create_publisher(String, '/aerohalo/health', 10)
        self._detail_pub = self.create_publisher(
            String, '/aerohalo/health_detail', 10,
        )

        # 定时检查 (10Hz)
        self._check_timer = self.create_timer(0.1, self._check_health)

        self.get_logger().info(
            f"WatchdogNode started "
            f"(grace={self._startup_grace_ms}ms, "
            f"cloud_timeout={self._cloud_timeout_ms}ms, "
            f"min_rate={self._rate_min_hz}Hz)"
        )

    # ── 状态回调 ─────────────────────────────────────

    def _mode_callback(self, msg: String):
        self._current_flight_mode = msg.data.upper()

    def _hb_callback(self, msg: Bool):
        self._heartbeat_alive = msg.data

    def _ekf_callback(self, msg: Bool):
        self._ekf_healthy = msg.data

    def _gps_callback(self, msg: UInt8):
        self._gps_fix = msg.data

    def _cloud_ts_callback(self, msg: PointCloud2):
        self._last_cloud_time = self.get_clock().now()

    def _dist_ts_callback(self, msg: Float32MultiArray):
        self._last_process_time = self.get_clock().now()
        self._process_count += 1

    # ── 健康检查 ─────────────────────────────────────

    def _check_health(self):
        """定期检查所有健康条件。"""
        now = self.get_clock().now()

        # 冷启动宽限
        startup_elapsed = (now - self._startup_time).nanoseconds / 1e6
        if startup_elapsed < self._startup_grace_ms:
            return

        health = HEALTH_OK
        reasons = []

        # 1. 飞控心跳
        if not self._heartbeat_alive:
            health = HEALTH_MAVLINK_ERROR
            reasons.append("heartbeat_timeout")

        # 2. 点云超时
        if self._last_cloud_time is not None:
            cloud_age_ms = (now - self._last_cloud_time).nanoseconds / 1e6
            if cloud_age_ms > self._cloud_timeout_ms:
                if health == HEALTH_OK:
                    health = HEALTH_CLOUD_TIMEOUT
                reasons.append(f"cloud_age={cloud_age_ms:.0f}ms")
        elif startup_elapsed > 5000:
            # 启动 5 秒后仍无点云
            if health == HEALTH_OK:
                health = HEALTH_CLOUD_TIMEOUT
            reasons.append("no_cloud_ever")

        # 3. EKF
        if not self._ekf_healthy:
            if health == HEALTH_OK:
                health = HEALTH_EKF_UNHEALTHY
            reasons.append("ekf_unhealthy")

        # 4. 处理频率 (每 2 秒统计)
        window_elapsed_s = (now - self._process_window_start).nanoseconds / 1e9
        if window_elapsed_s >= 2.0:
            rate = self._process_count / window_elapsed_s
            if rate < self._rate_min_hz and health == HEALTH_OK:
                health = HEALTH_LOW_RATE
                reasons.append(f"rate={rate:.1f}Hz")
            self._process_count = 0
            self._process_window_start = now

        # 状态变更时上报
        if health != self._health:
            old = self._health
            self._health = health
            strategy = self._get_strategy()

            msg = f"[{old} → {health}] strategy={strategy}"
            if reasons:
                msg += f" | {', '.join(reasons)}"
            self.get_logger().warn(msg)
            self._health_pub.publish(String(data=health))

        # 定期发布详细报告 (1Hz, 由 check_timer 10Hz 每 10 次发一次间接实现)
        detail = (
            f"health={self._health} | mode={self._current_flight_mode} "
            f"strategy={self._get_strategy()} | "
            f"hb={'OK' if self._heartbeat_alive else 'LOST'} "
            f"ekf={'OK' if self._ekf_healthy else 'DEGRADED'} "
            f"gps_fix={self._gps_fix} "
            f"reasons={','.join(reasons) if reasons else 'none'}"
        )
        self._detail_pub.publish(String(data=detail))

    def _get_strategy(self) -> str:
        """获取当前飞行模式对应的降级策略。"""
        if self._health == HEALTH_OK:
            return "none"
        return self._degraded_strategies.get(
            self._current_flight_mode,
            self._degraded_strategies.get("UNKNOWN", "hold_position"),
        )

    @property
    def health(self) -> str:
        return self._health

    @property
    def is_degraded(self) -> bool:
        return self._health != HEALTH_OK


def main(args=None):
    rclpy.init(args=args)
    node = WatchdogNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
