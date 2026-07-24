"""
mavlink_node.py — MAVLink 桥接节点。

双工: 发 OBSTACLE_DISTANCE + 收飞控状态并转为 ROS topic。

订阅:
  /aerohalo/distances  (Float32MultiArray[72]) — 障碍距离 (m)
  /aerohalo/status     (String) — 处理状态

发布 (从飞控 MAVLink 解析):
  /aerohalo/flight_mode     (String)   — 飞行模式 (如 LOITER, AUTO)
  /aerohalo/attitude        (Vector3)  — pitch, roll, yaw (度)
  /aerohalo/groundspeed     (Float32)  — 地速 (m/s)
  /aerohalo/position        (Float32MultiArray) — [lat, lon, alt_msl, heading_deg]
  /aerohalo/gps_fix         (UInt8)    — GPS 状态 (0=无, 3=3D fix)
  /aerohalo/ekf_healthy     (Bool)     — EKF 是否健康
  /aerohalo/heartbeat_alive (Bool)     — 飞控心跳是否存活 (看门狗用)

订阅 (新增):
  /aerohalo/guided_target (Float32MultiArray[4]) → SET_POSITION_TARGET_GLOBAL_INT

连接:
  /dev/ttyTHS1 @921600 → CUAV TELEM2
  pymavlink 直连, 不依赖 MAVROS

发送:
  OBSTACLE_DISTANCE (#330) @10Hz
  HEARTBEAT @1Hz (维持连接)
"""

import time
import threading
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, String, Bool, UInt8
from geometry_msgs.msg import Vector3

# pymavlink
try:
    from pymavlink import mavutil
    HAS_MAVLINK = True
except ImportError:
    HAS_MAVLINK = False

from aerohalo360.pipeline import NUM_SECTORS, MAX_DISTANCE_M, INVALID_CM
from aerohalo360.config import load_config

# MAVLink 消息 ID 常量
MAVLINK_MSG_ID_HEARTBEAT = 0
MAVLINK_MSG_ID_ATTITUDE = 30
MAVLINK_MSG_ID_GLOBAL_POSITION_INT = 33
MAVLINK_MSG_ID_SYS_STATUS = 1
MAVLINK_MSG_ID_GPS_RAW_INT = 24
MAVLINK_MSG_ID_EKF_STATUS_REPORT = 193

# ArduPilot 飞行模式 → 模式名映射
COPTER_MODES = {
    0: 'STABILIZE', 1: 'ACRO', 2: 'ALT_HOLD', 3: 'AUTO',
    4: 'GUIDED', 5: 'LOITER', 6: 'RTL', 7: 'CIRCLE',
    9: 'LAND', 11: 'DRIFT', 13: 'SPORT', 14: 'FLIP',
    15: 'AUTOTUNE', 16: 'POSHOLD', 17: 'BRAKE',
    18: 'THROW', 19: 'AVOID_ADSB', 20: 'GUIDED_NOGPS',
    21: 'SMART_RTL', 22: 'FLOWHOLD', 23: 'FOLLOW',
    24: 'ZIGZAG', 25: 'SYSTEMID', 26: 'AUTOROTATE',
}


class MavlinkNode(Node):
    """MAVLink 桥接节点 — 双向数据通道。"""

    def __init__(self, config_path: str | None = None):
        super().__init__('aerohalo_mavlink')

        if not HAS_MAVLINK:
            self.get_logger().fatal("pymavlink not installed! pip install pymavlink")
            raise RuntimeError("pymavlink required")

        config = load_config(config_path)
        ml_cfg = config.get('mavlink', {})

        # MAVLink 参数
        self._device = ml_cfg.get('device', '/dev/ttyTHS1')
        self._baud = ml_cfg.get('baud', 921600)
        self._rate_hz = ml_cfg.get('rate_hz', 10)
        self._src_system = ml_cfg.get('source_system', 1)
        self._src_component = ml_cfg.get('source_component', 25)

        # 飞控状态缓存
        self._flight_mode = 'UNKNOWN'
        self._pitch_deg = 0.0
        self._roll_deg = 0.0
        self._yaw_deg = 0.0
        self._groundspeed_ms = 0.0
        self._lat = 0.0
        self._lon = 0.0
        self._alt_msl = 0.0
        self._gps_fix = 0
        self._ekf_healthy = False
        self._last_heartbeat_time = 0.0

        # 上一帧距离
        self._latest_distances: list[float] = []
        self._latest_status = "INIT"
        self._seq = 0

        # ── 订阅 (ROS 侧) ──
        self._dist_sub = self.create_subscription(
            Float32MultiArray, '/aerohalo/distances', self._dist_callback, 10)
        self._status_sub = self.create_subscription(
            String, '/aerohalo/status', self._status_callback, 10)

        # ── 发布 (解析飞控 MAVLink → ROS) ──
        self._mode_pub = self.create_publisher(String, '/aerohalo/flight_mode', 10)
        self._att_pub = self.create_publisher(Vector3, '/aerohalo/attitude', 10)
        self._gs_pub = self.create_publisher(Float32MultiArray, '/aerohalo/groundspeed', 10)
        self._pos_pub = self.create_publisher(Float32MultiArray, '/aerohalo/position', 10)
        self._gps_pub = self.create_publisher(UInt8, '/aerohalo/gps_fix', 10)
        self._ekf_pub = self.create_publisher(Bool, '/aerohalo/ekf_healthy', 10)
        self._hb_pub = self.create_publisher(Bool, '/aerohalo/heartbeat_alive', 10)

        # ── 订阅: 全局规划器 GUIDED 指令 ──
        self._guided_sub = self.create_subscription(
            Float32MultiArray, '/aerohalo/guided_target', self._on_guided_target, 10)

        # ── MAVLink 连接 ──
        self._conn = self._connect()
        self._conn_running = True

        # 后台读串口线程
        self._recv_thread = threading.Thread(target=self._recv_loop, daemon=True)
        self._recv_thread.start()

        # 带数据请求的定时器 (替代 MAVROS, 自己请求)
        # ArduPilot TELEM2 默认会发 STREAM 消息, 但保守起见主动请求
        self._request_timer = self.create_timer(1.0, self._request_data)

        # 定时发送障碍数据 (锁定 10Hz)
        period_sec = 1.0 / self._rate_hz
        self._send_timer = self.create_timer(period_sec, self._send_obstacle_distance)

        # 定时心跳 (1Hz)
        self._hb_timer = self.create_timer(1.0, self._send_heartbeat)

        # 定时发布飞控状态到 ROS (10Hz, 虽然值变化慢但订阅者需要频率)
        self._state_pub_timer = self.create_timer(0.1, self._publish_state)

        # 心跳超时检查 (3 秒)
        self._hb_watchdog_timer = self.create_timer(0.5, self._check_heartbeat_timeout)

        self.get_logger().info(
            f"AeroHalo360 MavlinkNode started → {self._device} @{self._baud}"
        )

    # ── MAVLink 连接 ─────────────────────────────────

    def _connect(self):
        """建立 MAVLink 连接 (带重试)。"""
        for attempt in range(5):
            try:
                conn = mavutil.mavlink_connection(
                    device=self._device,
                    baud=self._baud,
                    source_system=self._src_system,
                    source_component=self._src_component,
                )
                self.get_logger().info(f"MAVLink connected: {self._device}")
                return conn
            except Exception as e:
                self.get_logger().warn(f"MAVLink connect attempt {attempt + 1}/5 failed: {e}")
                time.sleep(2)
        raise ConnectionError(f"Cannot connect to {self._device}")

    def _reconnect(self):
        """断开后自动重连 (指数退避)。"""
        delay = 1.0
        while self._conn_running:
            try:
                self._conn.close()
            except Exception:
                pass
            time.sleep(min(delay, 5.0))
            try:
                self._conn = self._connect()
                self.get_logger().info("MAVLink reconnected")
                return
            except Exception:
                self.get_logger().warn(f"Reconnect failed, retry in {delay:.0f}s")
                delay *= 1.5

    # ── 数据请求 ──────────────────────────────────────

    def _request_data(self):
        """主动请求飞控下发姿态和位置数据 (替代 MAVROS)。"""
        try:
            # 请求姿态 (10Hz)
            self._conn.mav.command_long_send(
                self._src_system, self._src_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                0,  # confirmation
                MAVLINK_MSG_ID_ATTITUDE,  # param1: msg_id
                100000,                     # param2: interval_us (10Hz)
                0, 0, 0, 0, 0,
            )
            # 请求全局位置 (5Hz)
            self._conn.mav.command_long_send(
                self._src_system, self._src_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                0, MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 200000,
                0, 0, 0, 0, 0,
            )
            # 请求系统状态 (2Hz)
            self._conn.mav.command_long_send(
                self._src_system, self._src_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                0, MAVLINK_MSG_ID_SYS_STATUS, 500000,
                0, 0, 0, 0, 0,
            )
            # 请求 GPS 状态 (1Hz)
            self._conn.mav.command_long_send(
                self._src_system, self._src_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                0, MAVLINK_MSG_ID_GPS_RAW_INT, 1000000,
                0, 0, 0, 0, 0,
            )
        except Exception as e:
            self.get_logger().debug(f"MAVLink request failed: {e}")

    # ── 接收: 解析飞控 MAVLink → 本地缓存 ────────────

    def _recv_loop(self):
        """后台读串口 + 解析 MAVLink 消息。"""
        while self._conn_running:
            try:
                msg = self._conn.recv_msg()
                if msg is None:
                    continue
                self._handle_mavlink_msg(msg)
            except Exception:
                if self._conn_running:
                    self.get_logger().error("MAVLink recv error, reconnecting...")
                    self._reconnect()

    def _handle_mavlink_msg(self, msg):
        """解析收到的 MAVLink 消息。"""
        msg_id = msg.get_msgId()

        if msg_id == MAVLINK_MSG_ID_HEARTBEAT:
            self._last_heartbeat_time = time.time()
            # ArduPilot HEARTBEAT: custom_mode 包含飞行模式
            if hasattr(msg, 'custom_mode'):
                mode_num = int(msg.custom_mode)
                self._flight_mode = COPTER_MODES.get(mode_num, f'MODE_{mode_num}')

        elif msg_id == MAVLINK_MSG_ID_ATTITUDE:
            self._pitch_deg = float(msg.pitch * 180.0 / 3.14159)  # rad → deg
            self._roll_deg = float(msg.roll * 180.0 / 3.14159)
            self._yaw_deg = float(msg.yaw * 180.0 / 3.14159)

        elif msg_id == MAVLINK_MSG_ID_GLOBAL_POSITION_INT:
            # 地速 = sqrt(vx² + vy²) (cm/s → m/s)
            vx = float(msg.vx) / 100.0
            vy = float(msg.vy) / 100.0
            self._groundspeed_ms = float((vx * vx + vy * vy) ** 0.5)
            # GPS 坐标 (度, lat/lon × 1e7 → float)
            self._lat = float(msg.lat) / 1e7
            self._lon = float(msg.lon) / 1e7
            self._alt_msl = float(msg.alt) / 1000.0  # mm → m

        elif msg_id == MAVLINK_MSG_ID_GPS_RAW_INT:
            # fix_type: 0=NoGPS, 2=2D, 3=3D, 4-6=RTK/DGPS
            self._gps_fix = int(msg.fix_type)

        elif msg_id == MAVLINK_MSG_ID_SYS_STATUS:
            # EKF 状态在 onboard_control_sensors_health 中
            # bit 1 (AHRS) = EKF primary
            health = int(msg.onboard_control_sensors_health)
            self._ekf_healthy = bool(health & (1 << 1))

        # EKF_STATUS_REPORT 是自定义消息 ID, 需要从 ardupilotmega dialect 获取
        # 简化处理: 用 SYS_STATUS 的 AHRS 位替代

    # ── 发布: 飞控状态 → ROS topics ─────────────────

    def _publish_state(self):
        """定时将缓存的状态发布为 ROS topic。"""
        now = self.get_clock().now()

        # 飞行模式 (选最大的频率, 其他 topic 可低频)
        mode_msg = String()
        mode_msg.data = self._flight_mode
        self._mode_pub.publish(mode_msg)

        # 姿态 (pitch, roll, yaw 度)
        att_msg = Vector3()
        att_msg.x = self._pitch_deg
        att_msg.y = self._roll_deg
        att_msg.z = self._yaw_deg
        self._att_pub.publish(att_msg)

        # 地速
        gs_msg = Float32MultiArray()
        gs_msg.data = [self._groundspeed_ms]
        self._gs_pub.publish(gs_msg)

        # GPS
        gps_msg = UInt8()
        gps_msg.data = self._gps_fix
        self._gps_pub.publish(gps_msg)

        # 位置 (lat, lon, alt, heading) — 供全局规划器使用
        pos_msg = Float32MultiArray()
        pos_msg.data = [float(self._lat), float(self._lon),
                        float(self._alt_msl), float(self._yaw_deg)]
        self._pos_pub.publish(pos_msg)

        # EKF
        ekf_msg = Bool()
        ekf_msg.data = self._ekf_healthy
        self._ekf_pub.publish(ekf_msg)

    def _check_heartbeat_timeout(self):
        """检查飞控心跳是否超时 (> 3s)。"""
        alive = (time.time() - self._last_heartbeat_time) < 3.0
        hb_msg = Bool()
        hb_msg.data = alive
        self._hb_pub.publish(hb_msg)

    # ── 接收: ROS 侧 (距离 / 状态 / GUIDED) ──────────

    def _dist_callback(self, msg: Float32MultiArray):
        self._latest_distances = list(msg.data)

    def _status_callback(self, msg: String):
        self._latest_status = msg.data

    def _on_guided_target(self, msg: Float32MultiArray):
        """收到全局规划器的航点 → 发送 MAVLink GUIDED 指令。"""
        if len(msg.data) < 4:
            return

        lat = float(msg.data[0])
        lon = float(msg.data[1])
        alt = float(msg.data[2])
        type_mask = int(msg.data[3])

        try:
            self._conn.mav.set_position_target_global_int_send(
                0,                          # time_boot_ms (0 = 不关心)
                self._src_system,           # target_system
                1,                          # target_component (飞控)
                6,                          # coordinate_frame (MAV_FRAME_GLOBAL_RELATIVE_ALT_INT)
                type_mask,                  # type_mask (447 = position only)
                int(lat * 1e7),             # lat_int (度 × 1e7)
                int(lon * 1e7),             # lon_int
                alt,                        # alt (m, relative)
                0.0, 0.0, 0.0,             # vx, vy, vz (ignored)
                0.0, 0.0, 0.0,             # afx, afy, afz (ignored)
                0.0, 0.0,                   # yaw, yaw_rate (ignored)
            )
        except Exception as e:
            self.get_logger().error(
                f"GUIDED send failed: {e}", throttle_duration_sec=5
            )

    # ── 发送: OBSTACLE_DISTANCE ──────────────────────

    def _send_obstacle_distance(self):
        """以固定频率发送 OBSTACLE_DISTANCE。"""
        if not self._latest_distances:
            return

        distances_cm = [INVALID_CM] * NUM_SECTORS
        for i, d in enumerate(self._latest_distances[:NUM_SECTORS]):
            if d < MAX_DISTANCE_M:
                distances_cm[i] = int(max(0, min(d * 100, 65534)))

        try:
            self._conn.mav.obstacle_distance_send(
                int(time.time() * 1e6),
                1,              # MAV_DISTANCE_SENSOR_LASER
                distances_cm,   # uint16[72]
                5,              # increment (5 deg)
                0,              # min_offset (cm)
                1000,           # max_distance (10m → cm)
                5.0,            # increment_f
                0.0,            # angle_offset
            )
            self._seq += 1
        except Exception as e:
            self.get_logger().error(
                f"OBSTACLE_DISTANCE send failed: {e}", throttle_duration_sec=5
            )

    def _send_heartbeat(self):
        """维持 MAVLink 连接的心跳。"""
        try:
            self._conn.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                0, 0, 0,
            )
        except Exception:
            pass

    def destroy_node(self):
        self._conn_running = False
        try:
            self._conn.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MavlinkNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
