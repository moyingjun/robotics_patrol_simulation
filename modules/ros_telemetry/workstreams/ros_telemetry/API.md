# C6 ROS 2 Telemetry Collector API

在已加载 ROS 2 Jazzy 的 Linux/WSL Python 环境中，将本目录加入 `PYTHONPATH`，即可导入。

```python
from telemetry_collector import TelemetryCollector

collector = TelemetryCollector()   # 使用当前 ROS_DOMAIN_ID
collector.start(run_id)
try:
    snapshot = collector.latest_snapshot()
    events = collector.drain_events(64)
    health = collector.health()
finally:
    collector.close()
```

| 调用 | 行为 |
| --- | --- |
| `start(run_id)` | 启动专用 ROS context 和后台线程。话题发现与取样异步完成。正在运行的同一 ID 重复调用为幂等。 |
| `latest_snapshot()` | 返回 `schema_version`、`run_id`、`source`、按流键索引的 `events` 和同一时点的 `health`。快照可重复读取。 |
| `drain_events(max_items)` | 最多移除并返回指定数量的已接收事件，按全局 `sequence` 递增。单消费队列，零表示不取。 |
| `health()` | 返回 `state`（`IDLE`、`RUNNING` 或 `FAILED`）、`channels`、队列深度和容量、丢弃计数与最近序列号。 |
| `close()` | 停止线程，销毁节点和专用 context，清空当前 run 的快照、队列与 TF。可重复调用。 |

返回对象可直接 JSON 编码和修改，调用方的修改不会影响采集器。每个流的 `health.channels[key]` 包含 `status`、`reason`、接收年龄 `age_s`、过期阈值和最近序列号。已绑定流同时返回实际 ROS 类型、已发现的发布节点和请求 QoS。状态含义如下。

| 状态 | 含义 |
| --- | --- |
| `OK` | 已收到有效报文，符合该流的过期规则。 |
| `NOT_AVAILABLE` | 从未收到有效数据，或当前消息类型、发布拓扑不符合绑定条件。查看 `reason`，例如 `awaiting_sample`、`no_publisher`、`unsupported_message_type`、`ambiguous_publishers`、`no_verified_topic`。 |
| `STALE` | 已收到过观测，随后超过有效期、发布者断开或工作线程失败。快照仍提供最近真实观测，调用方用状态判断能否展示为当前值。 |

新鲜度使用本地单调接收时钟。地图服务器的静态地图、`tf_static` 和按变化发布的状态在发布者在线时保留最后一次观测。默认 SLAM 地图阈值为 20 秒。尚未观察到的生命周期或碰撞状态为 `NOT_AVAILABLE`。无样本、转换失败、队列丢弃都保留真实观测语义。

## 事件

| 字段 | 定义 |
| --- | --- |
| `schema_version`、`run_id`、`source` | `1`、调用方传入的 ID、固定字符串 `LIVE`。 |
| `kind`、`topic`、`message_type` | 语义、原始 ROS 话题、完整消息类型。派生定位使用 `kind=pose` 和 `message_type=tf2_derived`。 |
| `frame_id`、`stamp_ns` | ROS header 的 frame 和纳秒时间戳。没有 header 时取 `null`，生命周期事件使用其原始 `timestamp`。TF 数组逐条保留 frame 和 stamp。 |
| `received_timestamp`、`sequence` | ISO 8601 UTC 本地接收时间。每个 run 接收事件的递增编号，从 1 开始。队列淘汰和单独读取快照可能造成跳号。 |
| `payload` | 下表所示字段。 |

| 流键 | 内容 |
| --- | --- |
| `scan` | `angle_min`、`angle_max`、`angle_increment`（弧度）、`range_min`、`range_max`（米）、`time_increment`、`scan_time`、`ranges`、`intensities`。非有限数在数组内为 `null`。用 `range_special` 或 `intensity_special` 的下标清单区分 `nan`、`positive_infinity` 和 `negative_infinity`。 |
| `tf`、`tf_static` | `transforms[]`，每项含父帧、子帧、原始时间戳、平移和四元数。 |
| `pose` | `map` 中的 `base_link` 位置、四元数和 yaw，默认从同一非零里程计时间戳查询 TF。包括 `child_frame_id` 和 `odom_stamp_ns`。 |
| `odom` | `child_frame_id`、`pose`、`covariance`、`twist` 和 `twist_covariance`。frame 和单位沿用 ROS。 |
| `global_path`、`local_trajectory` | `poses[]` 的每项保留原始 frame、时间戳、完整三维位置和四元数，顺序与 ROS 报文一致。 |
| `map`、`local_costmap`、`global_costmap` | `width`、`height`、`resolution`（米/格）、`origin`、`origin_yaw`（弧度）、`map_load_stamp_ns`、编码与栅格数据。 |
| `local_costmap_raw`、`global_costmap_raw` | 同类元数据，额外含 `layer`、`update_stamp_ns`，保留 Nav2 原始无符号 cost 值。 |
| `slam_status`、`navigation_lifecycle`、`safety_lifecycle` | 原始生命周期 `transition`、`start_state`、`goal_state` 的 `id` 和 `label`。 |
| `slam_pose` | SLAM Toolbox 原始位置、四元数和协方差。 |
| `navigation_status`、`navigate_through_poses_status`、`follow_waypoints_status` | `kind=navigation_status`，`goals[]` 含原始 UUID（32 字符十六进制）、`accepted_stamp_ns`、数值 `status`。 |
| `cmd_vel`、`cmd_vel_nav`、`cmd_vel_smoothed`、`cmd_vel_arbitrated` | `kind=motion`，`linear` 和 `angular` 的三个轴。分别保留话题语义。 |
| `safety_status` | Collision Monitor 的 `action_type` 和 `polygon_name`。 |
| `arbiter_status` | 当前 C5 未发现可订阅的结构化状态话题，健康状态为 `NOT_AVAILABLE`。 |

### 栅格解码

`payload.data` 使用 `zlib+base64`。解压后恰好有 `width * height` 字节，按 `row * width + column` 查找。标准 OccupancyGrid 使用 `int8`，未知占用值为 `-1`。原始 Nav2 Costmap 使用 `uint8`。

```python
from array import array
from base64 import b64decode
from zlib import decompress
from telemetry_collector import grid_cell_center, grid_world_to_cell

cells = array("b" if grid["cell_type"] == "int8" else "B",
              decompress(b64decode(grid["data"])))
x, y = grid_cell_center(grid, column, row)   # 相对栅格 header.frame_id
cell = grid_world_to_cell(grid, x, y)        # (column, row) 或 None
```

### 配置

`TelemetryCollector` 的可选关键字包括 `domain_id`、`streams` 和 `map_frame`、`odom_frame`、`base_frame`。可用 `dataclasses.replace(DEFAULT_STREAMS[key], topic=...)` 覆盖已验证的流或设置过期阈值。话题使用绝对名称。未知消息类型将返回 `NOT_AVAILABLE`。

默认入口队列最多 32 条，单条序列化消息最多 2 MiB。事件队列最多 128 条及 8 MiB，单个 JSON 事件最多 1 MiB。快照每个流仅保留一条独立最新观测。构造参数依次为 `ingress_capacity`、`max_message_bytes`、`event_capacity`、`event_byte_capacity`、`max_event_bytes`。满队列丢弃最旧事件，超尺寸与并发争用丢弃会在 `health().dropped` 中计数。ROS 回调只将有界的序列化字节交给工作线程，解码、TF 查询和压缩在工作线程完成。