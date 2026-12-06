# AtomCan

AtomF3 标准 CAN IMU 接收模块：21-bit 压缩帧解码、安装坐标系对齐与连续偏航角解卷绕 / AtomF3 classic-CAN IMU receiver Module with 21-bit packed frame decoding, mounting frame alignment, and continuous yaw unwrapping

## 1. 模块作用 / Purpose

`AtomCan` 用于在经典 CAN（1 Mbps）总线上接收 AtomF3 IMU 发送的 `GYRO`（`can_id + 1`）与 `EULR`（`can_id + 3`）标准帧，按安装旋转 `rotation` 对齐至车体 FLU 坐标系并执行连续偏航角解卷绕，随后以 `LibXR::Topic` 发布欧拉角与角速度。模块同时在 `RamFS` 中注册 `atom_can` 诊断命令，输出在线状态、包龄及收发与丢帧计数。

`AtomCan` receives `GYRO` (`can_id + 1`) and `EULR` (`can_id + 3`) standard frames from an AtomF3 IMU over classic CAN (1 Mbps), aligns orientation and angular rates into the vehicle FLU frame using `rotation`, applies continuous yaw unwrapping, and publishes Euler angles and angular velocity via `LibXR::Topic`. It also registers the `atom_can` diagnostic command in `RamFS` to report online state, packet age, and frame counters.

## 2. 控制路径与约定 / Control Paths and Conventions

### 2.1 CAN 帧协议 / Wire Protocol

每帧为 8 字节经典 CAN 标准帧，载荷中前 63 bit 按小端顺序打包 3 个 21-bit 无符号定点数（`ENCODER_21_MAX_INT = (1 << 21) - 1`）：

| 帧 ID | 类型 | `data1` (`[20:0]`) | `data2` (`[41:21]`) | `data3` (`[62:42]`) | 量程 |
| --- | --- | --- | --- | --- | --- |
| `can_id + 1` | `GYRO` | `gx` | `gy` | `gz` | `±2000 °/s` (`rad/s`) |
| `can_id + 3` | `EULR` | `pitch` | `roll` | `yaw` | `±π rad` |

Each packet is an 8-byte classic CAN standard frame whose first 63 bits pack three 21-bit unsigned values (`ENCODER_21_MAX_INT = (1 << 21) - 1`) in little-endian order:

| CAN ID | Frame | `data1` (`[20:0]`) | `data2` (`[41:21]`) | `data3` (`[62:42]`) | Range |
| --- | --- | --- | --- | --- | --- |
| `can_id + 1` | `GYRO` | `gx` | `gy` | `gz` | `±2000 deg/s` (`rad/s`) |
| `can_id + 3` | `EULR` | `pitch` | `roll` | `yaw` | `±pi rad` |

### 2.2 接收、对齐与离线路径 / RX, Alignment, and Offline Handling

ISR 回调与工作线程通过 16 槽 SPSC 环形缓冲 `rx_ring_` 解耦；缓冲满时递增 `rx_drop_cnt_` 并丢弃新帧，未满时入队并通过 `rx_sem_` 唤醒高优先级解析线程。

对齐与解卷绕路径：有效 `GYRO` 帧左乘 `rotation` 后直接发布至 `gyro_topic_name`；有效 `EULR` 帧由 `EulerAngle(rol, pit, yaw)` 构造四元数 `q_raw`，计算 `q_aligned = q_raw * (-rotation)` 并转换 ZYX 欧拉角，再利用 `std::remainderf` 对 Z 轴偏航角连续解卷绕输出 `yaw_total_`。当超过 `offline_timeout_ms` 未收到有效帧时，模块在在线转离线边沿复位解卷绕初始化状态并发布零角速度矢量。

The ISR callback and RX worker thread are decoupled through a 16-slot SPSC ring buffer `rx_ring_`. Incoming frames are queued and signaled via `rx_sem_`, or counted in `rx_drop_cnt_` when the ring is full.

For valid `GYRO` frames, the decoded vector is rotated by `rotation` and published on `gyro_topic_name`. For valid `EULR` frames, `EulerAngle(rol, pit, yaw)` is converted to quaternion `q_raw`, aligned via `q_aligned = q_raw * (-rotation)`, decomposed back to ZYX Euler angles, and continuously unwrapped along Z via `std::remainderf` into `yaw_total_`. When no valid frame arrives within `offline_timeout_ms`, the online-to-offline edge resets yaw unwrapping and publishes a zero angular-velocity vector.

## 3. 构造接口 / Constructor

```cpp
AtomCan(LibXR::CAN& can_bus, LibXR::RamFS& ramfs, const Param& param = {})
```

依赖：

- `can_bus`：`LibXR::CAN&`，连接 AtomF3 IMU 的经典 CAN 外设实例。
- `ramfs`：`LibXR::RamFS&`，用于注册 `atom_can` 诊断命令文件。

配置参数（`AtomCan::Param`）：

- `can_id`：`uint32_t`，AtomF3 基础标准帧 ID，默认 `48U`（`0x30`，监听 `can_id .. can_id + 4`）。
- `rotation`：`LibXR::Quaternion<float>`，安装旋转四元数（对齐车体 FLU 坐标系），默认 `{1.0f, 0.0f, 0.0f, 0.0f}`。
- `offline_timeout_ms`：`uint32_t`，离线超时阈值 (ms)，默认 `50U`。
- `euler_topic_name`、`gyro_topic_name`：`const char*`，输出 Topic 名称，默认 `"big_yaw_euler"` 与 `"big_yaw_gyro"`。
- `task_stack_depth`、`thread_priority`：接收线程栈大小（默认 `1536U`）与线程优先级（默认 `LibXR::Thread::Priority::HIGH`）。

Dependencies:

- `can_bus`: `LibXR::CAN&`, classic CAN peripheral connected to the AtomF3 IMU.
- `ramfs`: `LibXR::RamFS&`, `RamFS` instance registering `atom_can`.

Configuration parameters (`AtomCan::Param`):

- `can_id`: `uint32_t`, AtomF3 base standard CAN ID, default `48U` (`0x30`, subscribing to `can_id .. can_id + 4`).
- `rotation`: `LibXR::Quaternion<float>`, mounting quaternion aligning to the vehicle FLU frame, default `{1.0f, 0.0f, 0.0f, 0.0f}`.
- `offline_timeout_ms`: `uint32_t`, offline timeout threshold (ms), default `50U`.
- `euler_topic_name`, `gyro_topic_name`: `const char*`, published Topic names defaulting to `"big_yaw_euler"` and `"big_yaw_gyro"`.
- `task_stack_depth`, `thread_priority`: RX thread stack depth (default `1536U`) and priority (default `LibXR::Thread::Priority::HIGH`).

## 4. Topic

| 方向 | 默认名称 | 类型 | 说明 |
| --- | --- | --- | --- |
| 发布 | `big_yaw_euler` | `LibXR::EulerAngle<float>` | 对齐并连续解卷绕 yaw 的 ZYX 欧拉角 (rad) |
| 发布 | `big_yaw_gyro` | `Eigen::Matrix<float, 3, 1>` | 对齐后的三轴角速度 (rad/s)，离线边沿发布零矢量 |

| Direction | Default Name | Type | Description |
| --- | --- | --- | --- |
| Publish | `big_yaw_euler` | `LibXR::EulerAngle<float>` | Aligned ZYX Euler angles with continuous yaw unwrapping (rad) |
| Publish | `big_yaw_gyro` | `Eigen::Matrix<float, 3, 1>` | Aligned angular velocity (rad/s), zeroed on offline transition |

## 5. 配置示例 / Configuration Example

```yaml
modules:
  - module: SCNU-Vanguard/AtomCan
    id: atom_can
    args:
      - can_bus: can1
      - ramfs: ramfs
      - param:
          can_id: 48U
          rotation: '{1.0f, 0.0f, 0.0f, 0.0f}'
          offline_timeout_ms: 50U
          euler_topic_name: "big_yaw_euler"
          gyro_topic_name: "big_yaw_gyro"
          task_stack_depth: 1536U
          thread_priority: LibXR::Thread::Priority::HIGH
```

## 6. 依赖与硬件 / Dependencies and Hardware

依赖模块：`LibXR`。

硬件与 BSP 要求：使用 1 Mbps 经典 CAN 与 AtomF3 通信；复用已挂电机的总线（如 `can1`）时，可通过 Atom 串口壳配置仅输出 `gyro` 与 `eulr` 并设置合适发送周期（如 `set_delay 4`，约 500 Hz）以控制总线负载。

Depends on `LibXR`. Requires a 1 Mbps classic CAN bus wired to the AtomF3 (`1: CANL, 2: CANH, 3: GND, 4: +5V_IN`). When sharing a bus with motors such as `can1`, configure AtomF3 to output `gyro` and `eulr` only with a bounded rate such as `set_delay 4` (~500 Hz) to keep bus load within margin.
