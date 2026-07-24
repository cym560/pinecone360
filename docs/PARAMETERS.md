# AeroHalo360 全部参数汇总

## 一、算法管线参数

### 1.1 置信度过滤 (tag_filter)

| 参数 | 默认值 | 范围 | 说明 |
|------|--------|------|------|
| `enable` | `true` | — | 启用 Mid-360 tag 字段过滤 |
| `min_confidence` | `1` | 0-3 | 0=只丢纯噪点, 1=晴天室外, 2=大雨/雾天, 3=只保留最高置信度 |

### 1.2 姿态补偿 (attitude_compensation)

| 参数 | 默认值 | 范围 | 说明 |
|------|--------|------|------|
| `enable` | `true` | — | 启用俯仰/横滚补偿 |
| `max_pitch_deg` | `5.0` | 1-30° | 俯仰/横滚超过此值触发补偿，低于此值跳过（省计算） |

### 1.3 距离过滤 (range_filter)

| 参数 | 默认值 | 范围 | 说明 |
|------|--------|------|------|
| `min_range_m` | `0.25` | 0.1-1.0 m | LiDAR 盲区 (0.1m) + 余量，比这近的点不可靠 |
| `max_range_m` | `10.0` | 5-40 m | 静态最大探测距离；飞行中会被速度自适应覆盖 |

### 1.4 高度过滤 (height_filter)

| 参数 | 默认值 | 范围 | 说明 |
|------|--------|------|------|
| `z_min_m` | `-0.40` | -2.0 ~ 0 m | 机身下方：地面起伏、草、石子 |
| `z_max_m` | `1.20` | 0.5 ~ 5.0 m | 机身上方：飞行安全层上限，超过此高度不理 |

### 1.5 自屏蔽 (self_masks)

| 参数 | 类型 | 说明 |
|------|------|------|
| `body` | CropBox | 机身 | `min: [-0.45,-0.45,-0.30]` `max: [0.45,0.45,0.25]` |
| `front_mount` | CropBox | 前挂载 | `min: [0.10,-0.10,-0.20]` `max: [0.45,0.10,0.30]` |
| `landing_gear_left` | CropBox | 左起落架 | `min: [-0.30,0.25,-0.60]` `max: [0.30,0.45,0.05]` |
| `landing_gear_right` | CropBox | 右起落架 | `min: [-0.30,-0.45,-0.60]` `max: [0.30,-0.25,0.05]` |

> **必须通过 rosbag + RViz 实测标定。** 以上是示例值。

### 1.6 体素降采样 (voxel_filter)

| 参数 | 默认值 | 范围 | 说明 |
|------|--------|------|------|
| `enable` | `true` | — | — |
| `leaf_size_m` | `0.05` | 0.03-0.20 m | 越小精度越高 CPU 越重；Nano 推荐 0.05-0.08 |

### 1.7 半径离群点 (radius_outlier)

| 参数 | 默认值 | 范围 | 说明 |
|------|--------|------|------|
| `enable` | `true` | — | — |
| `radius_m` | `0.15` | 0.05-0.50 m | 搜索半径 |
| `min_neighbors` | `2` | 1-5 | 最少邻居数；1 太敏感，5 会删边沿真实点 |

### 1.8 统计离群点 (statistical_outlier)

| 参数 | 默认值 | 范围 | 说明 |
|------|--------|------|------|
| `enable` | `false` | — | 默认关闭：假设数据非高斯，会误删室外结构点 |
| `mean_k` | `16` | 8-32 | 近邻数 |
| `stddev_mul` | `1.2` | 0.5-3.0 | 标准差倍数阈值 |

### 1.9 扇区分仓 (sector)

| 参数 | 默认值 | 范围 | 说明 |
|------|--------|------|------|
| `num_sectors` | `72` | 36-72 | 固定 72 (MAVLink OBSTACLE_DISTANCE 协议限制) |
| `sector_deg` | `5.0` | 5-10° | 每扇区角度 |
| `percentile` | `20` | 0-50 | 0=取最小值(敏感), 20=稳健, 50=中位数(保守) |
| `min_points` | `3` | 1-10 | 扇区最少点数，低于此值视为无数据 |
| `adaptive_bins` | `true` | — | 自适应 radial bin (近细远粗) |

**自适应 bin 配置 (内置常量)**：

| 距离段 | bin 宽度 | bin 数量 | 覆盖范围 |
|--------|---------|---------|---------|
| 0 ~ 0.5m | 0.10m | 5 | 近距精细 |
| 0.5 ~ 3.0m | 0.25m | 10 | 中距标准 |
| 3.0 ~ 10.0m | 0.50m | 14 | 远距粗 |

### 1.10 时域滤波 (temporal_filter)

| 参数 | 默认值 | 范围 | 说明 |
|------|--------|------|------|
| `enable` | `true` | — | — |
| `receding_alpha` | `0.4` | 0.1-1.0 | 远离平滑系数: 0=完全不变, 1=完全更新 |
| `clear_frames` | `3` | 1-10 | 连续无数据帧后清空该扇区 |
| `approaching_immediate` | `true` | — | 靠近时 α=1.0 (立即更新) |

**内置：扇区空间关联**：

| 参数 | 值 | 说明 |
|------|-----|------|
| 占据网格 | 72 × 40 × 1 byte = 2.88 KB | 极坐标网格 |
| 匹配容差 | ±2 bins (±0.5m) + ±3 扇区 (±15°) | 追踪旋转后跳扇区的障碍物 |

### 1.11 角度膨胀 (inflation)

| 参数 | 默认值 | 范围 | 说明 |
|------|--------|------|------|
| `enable` | `true` | — | — |
| `vehicle_radius_m` | `0.45` | 0.2-1.0 m | 飞行器半径 (含旋翼) |
| `safety_extra_m` | `0.25` | 0.1-1.0 m | 额外安全余量 |
| `max_inflate_bins` | `6` | 3-12 | 最大膨胀扇区数 (≈ ±30°) |

### 1.12 速度自适应 (speed_adaptive)

| 参数 | 默认值 | 范围 | 说明 |
|------|--------|------|------|
| `enable` | `true` | — | — |
| `min_range_m` | `5.0` | 3-10 m | 最小前瞻距离 (悬停时) |
| `range_per_ms` | `1.5` | 1.0-3.0 | 系数: max_range = groundspeed × 系数 |

**max_range 计算实例**：

| 地速 | max_range | 飞行模式 |
|------|-----------|---------|
| 0 m/s (悬停) | 10.0 m | Loiter / PosHold |
| 5 m/s | 7.5 m | 低速巡航 |
| 10 m/s | 15.0 m | AUTO 航点 |
| 15 m/s | 22.5 m | 高速巡航 |
| 20 m/s | 30.0 m | 极速 (受限于 Mid-360 40m 规格) |

---

## 二、MAVLink 连接参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `device` | `/dev/ttyTHS1` | Jetson UART 设备 |
| `baud` | `921600` | 波特率 |
| `rate_hz` | `10` | OBSTACLE_DISTANCE 发送频率 |
| `source_system` | `1` | MAVLink 系统 ID |
| `source_component` | `25` | MAV_COMP_ID_PERIPHERAL_SENSOR |
| `dialect` | `ardupilotmega` | MAVLink 方言 |

### MAVLink 消息字段 (OBSTACLE_DISTANCE #330)

| 字段 | 类型 | 值 | 说明 |
|------|------|-----|------|
| `time_usec` | uint64 | 自动填充 | 微秒时间戳 |
| `sensor_type` | uint8 | `1` | MAV_DISTANCE_SENSOR_LASER |
| `distances[72]` | uint16 | 0-65535 | 距离 (cm), 65535=无数据 |
| `increment` | uint8 | `5` | 扇区间隔 (°) |
| `min_offset` | uint16 | `0` | 第一个扇区的偏移 (cm) |
| `max_distance` | uint16 | `1000` | 最大有效距离 (10m → cm) |
| `increment_f` | float | `5.0` | 扇区间隔 (浮点) |
| `angle_offset` | float | `0.0` | 0° 方向 = 机头 |

---

## 三、ArduPilot 飞控参数

### 3.1 避障使能

| 参数 | 值 | 说明 |
|------|-----|------|
| `PRX1_TYPE` | `2` | 传感器类型: MAVLink |
| `AVOID_ENABLE` | `7` | 启用模式: Loiter(1) + AUTO(2) + GUIDED(4) + RTL(0) |
| `OA_TYPE` | `1` | 避障算法: BendyRuler |

### 3.2 BendyRuler 调参

| 参数 | 推荐值 | 范围 | 说明 |
|------|--------|------|------|
| `OA_BR_LOOKAHEAD` | `800` | 200-2000 cm | 前瞻距离 |
| `OA_BR_CONT_RATIO` | `0` | 0-1 | 保守度: 0=最保守 (最大安全) |
| `OA_MARGIN_MAX` | `300` | 100-500 cm | 最大安全余量 |
| `OA_BR_TYPE` | `0` | 0-2 | 0=水平避障, 1=垂直, 2=3D |

### 3.3 串口配置 (TELEM2 → Jetson)

| 参数 | 值 | 说明 |
|------|-----|------|
| `SERIAL2_BAUD` | `921` | 波特率 921600 |
| `SERIAL2_PROTOCOL` | `2` | 协议: MAVLink 2 |
| `SERIAL2_OPTIONS` | `0` | 默认 |

### 3.4 RC 控制 (可选)

| 参数 | 值 | 说明 |
|------|-----|------|
| `RC7_OPTION` | `40` | RC7 通道: 避障开关 |

### 3.5 避障行为

| 参数 | 推荐值 | 说明 |
|------|--------|------|
| `AVOID_BEHAVE` | `0` | 0=滑行(推荐), 1=停止 |
| `AVOID_ALT_MIN` | `0` | 避障时的最小高度 (cm, 0=不限制) |
| `AVOID_DIST_MAX` | `1000` | 收到的最远距离 (cm), 匹配 OBSTACLE_DISTANCE max_distance |

---

## 四、看门狗参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `cloud_timeout_ms` | `300` | 点云超时阈值 |
| `rate_min_hz` | `5` | 最低处理频率 |
| `startup_grace_ms` | `20000` | 冷启动宽限期 (Mid-360 预热 ~15s) |

### 降级策略 (按飞行模式)

| 飞行模式 | 策略 | 行为 |
|---------|------|------|
| Loiter | `hold_position` | 悬停, 不引入虚拟墙 |
| PosHold | `hold_position` | 悬停 |
| AUTO | `pause_mission` | 暂停航点序列 |
| GUIDED | `pause_mission` | 暂停等待指令 |
| RTL | `ignore` | 不拦, 正常返航 |
| LAND | `ignore` | 不拦, 正常降落 |
| AltHold | `hold_position` | 悬停 |
| Stabilize | `ignore` | 手动模式不干预 |

### 健康状态枚举

| 状态码 | 含义 | 触发条件 |
|--------|------|---------|
| `OK` | 正常 | — |
| `DEGRADED_CLOUD_TIMEOUT` | 点云丢失 | 最后点云 > 300ms |
| `DEGRADED_TF_FAILED` | 坐标系错误 | TF 变换不可用 |
| `DEGRADED_EMPTY_CLOUD` | 空点云 | 连续收到空帧 |
| `DEGRADED_MAVLINK_ERROR` | 连接断开 | 飞控串口通信失败 |
| `DEGRADED_LOW_RATE` | 频率不足 | 处理频率 < 5Hz |

---

## 五、ROS 2 接口

### 5.1 订阅的主题

| 主题 | 类型 | QoS | 来源 |
|------|------|-----|------|
| `/livox/lidar/pointcloud` | `PointCloud2` | BEST_EFFORT | livox_ros_driver2 |
| `/mavros/imu/data` | `Imu` | DEFAULT | mavros |
| `/mavros/global_position/local` | `Odometry` | DEFAULT | mavros |
| `/aerohalo/distances` | `Float32MultiArray` | DEFAULT | processor_node → mavlink_node |

### 5.2 发布的主题

| 主题 | 类型 | 频率 | 订阅者 |
|------|------|------|--------|
| `/aerohalo/distances` | `Float32MultiArray[72]` | 10 Hz | mavlink_node |
| `/aerohalo/filtered_cloud` | `PointCloud2` | 10 Hz (调试) | RViz / rosbag |
| `/aerohalo/status` | `String` | ~0.2 Hz | 日志 / 地面站 |
| `/aerohalo/health` | `String` | 10 Hz | watchdog 状态 |

---

## 六、硬件规格参数

### 6.1 Livox Mid-360

| 参数 | 值 |
|------|-----|
| 重量 | 265 g |
| 尺寸 | 65 × 65 × 60 mm |
| 水平 FOV | 360° |
| 垂直 FOV | -7° ~ +52° (共 59°) |
| 探测距离 | 40 m @10% 反射率 / 70 m @80% |
| 盲区 | 0.1 m |
| 点频 | 200,000 pts/s |
| 帧率 | 10 Hz |
| 测距精度 (1σ) | ≤ 2 cm @10m |
| 角度精度 (1σ) | < 0.15° |
| 激光波长 | 905 nm |
| 激光安全 | Class 1 (IEC 60825-1:2014) |
| 防护等级 | IP67 |
| 工作温度 | -20°C ~ +55°C |
| 工作电压 | 9-27 V DC |
| 平均功耗 | 6.5 W |
| 启动峰值 | 18 W (<35°C, ~8s) / 9 W (>35°C, ~8s) |
| 自加热 | 最高 14 W (-20°C ~ 0°C, 最长 10 min) |
| 数据接口 | 100BASE-TX Ethernet (M12 航插) |
| 同步 | IEEE 1588 PTPv2 / GPS PPS + GPRMC |
| 内置 IMU | ICM-40609 (200 Hz) |

### 6.2 Jetson Nano

| 参数 | 值 |
|------|-----|
| CPU | Quad-core ARM Cortex-A57 @1.43 GHz |
| GPU | 128-core Maxwell |
| 内存 | 4 GB LPDDR4, 25.6 GB/s |
| 存储 | microSD (建议 64GB+) |
| 功耗 | 5-10 W |
| 重量 | ~100 g (模组) |
| 尺寸 | 69.6 × 45 mm (模组) |

### 6.3 计算性能实测

| 场景 | 点数 | 处理延迟 | 余量 |
|------|------|---------|------|
| 开阔场地 | 20,000 → ~5000 | 11-12 ms | 8× (100ms 帧间隔) |
| 复杂环境 | 20,000 → ~10,000 | 15-20 ms | 5× |
| 极端 (密集障碍) | 20,000 → ~15,000 | 25-30 ms | 3× |

---

## 七、系统物理参数

### 7.1 增重清单

| 组件 | 重量 |
|------|------|
| Mid-360 | 265 g |
| Jetson Nano (模组+载板) | ~150 g |
| M12 转 RJ45 线 | ~30 g |
| 串口线 + BEC + 支架 | ~50 g |
| **总计** | **~500 g** |

### 7.2 功耗预算

| 组件 | 平均功耗 | 峰值功耗 |
|------|---------|---------|
| Mid-360 | 6.5 W | 18 W (冷启动) |
| Jetson Nano | 5-8 W | 10 W |
| 12V → 5V BEC 损耗 | ~1 W | ~2 W |
| **总计** | **~15 W** | **~30 W** |
| 6S 22,000mAh 电池可支撑 | ~2.5 h | — |

---

## 八、环境限制

| 条件 | 限制 | 说明 |
|------|------|------|
| 工作温度 | -20°C ~ +50°C | Mid-360 下限; Jetson 下限 0°C (需加热) |
| 雨天 | 小雨可飞 | tag 过滤启用; 暴雨不建议 |
| 雾天 | 中雾可飞 | 点上减少 ~30%, min_confidence 调高 |
| 高度上限 | 2.5D: z_max=1.2m 内 | 上方树枝 > 1.2m 不理; 需飞行前预设高度 |
| 速度上限 | ~20 m/s | 受限于 Mid-360 40m 最大探测距离 |
| 最小障碍尺寸 | ~5 cm | 0.05m voxel 以下可能漏检; 电线风险 |
| 垂直盲区 | 上方 >52° | 不可做顶部避障 |

---

## 九、可调优参数优先级

当需要现场调参时，按以下顺序：

| 优先级 | 参数 | 调整方向 | 症状 |
|--------|------|---------|------|
| **1** | `voxel_filter.leaf_size_m` | 调大降 CPU, 调小提精度 | 处理延迟高 → 调大; 障碍粒度太粗 → 调小 |
| **2** | `range_filter.max_range_m` | 静态值 | 视场不够 → 调大; 假障碍太多 → 调小 |
| **3** | `inflation.vehicle_radius_m` | 实际测量 | 擦边过近 → 调大; 过度保守 → 调小 |
| **4** | `height_filter.z_max_m` | 飞行高度 | 低飞 → 减小; 环境多高障碍 → 增大 |
| **5** | `sector.percentile` | 0-50 | 漏检 → 减小; 误报 → 增大 |
| **6** | `temporal_filter.receding_alpha` | 0.1-1.0 | 障碍闪烁 → 减小; 响应慢 → 增大 |
| **7** | `self_masks.*` | rosbag 标定 | 固定方位假障碍 → 调整 CropBox |
| **8** | `radius_outlier.radius_m` | 0.05-0.5 | 散点太多 → 调大; 稀疏障碍漏检 → 调小 |
