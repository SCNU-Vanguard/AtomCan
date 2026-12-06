#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: AtomF3 CAN IMU 接收模块（解码 GYRO/EULR 21-bit 帧、坐标系对齐与连续 Yaw 解卷绕）/ AtomF3 CAN IMU receiver module
depends: []
=== END MANIFEST === */
// clang-format on

#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <utility>

#include "can.hpp"
#include "libxr_def.hpp"
#include "libxr_type.hpp"
#include "message.hpp"
#include "ramfs.hpp"
#include "semaphore.hpp"
#include "thread.hpp"
#include "timebase.hpp"
#include "transform.hpp"

/**
 * @brief AtomF3 CAN IMU 接收参数配置。
 *        AtomF3 CAN IMU receiver configuration parameters.
 */
struct AtomCanParam
{
  uint32_t can_id = 48U;  ///< 基础 CAN ID（默认 0x30）/ Base CAN ID (default 0x30)
  LibXR::Quaternion<float> rotation = {
      1.0f, 0.0f, 0.0f, 0.0f};        ///< 安装旋转四元数 / Mounting quaternion (FLU)
  uint32_t offline_timeout_ms = 50U;  ///< 离线超时阈值 (ms) / Offline timeout (ms)
  const char* euler_topic_name =
      "big_yaw_euler";  ///< 解卷绕欧拉角 Topic 名称 / Euler topic name
  const char* gyro_topic_name = "big_yaw_gyro";  ///< 角速度 Topic 名称 / Gyro topic name
  uint32_t task_stack_depth = 1536U;  ///< 接收线程栈大小 / RX thread stack depth
  LibXR::Thread::Priority thread_priority =
      LibXR::Thread::Priority::HIGH;  ///< 接收线程优先级 / RX thread priority
};

/**
 * @brief AtomF3 CAN IMU 接收与解卷绕模块：在标准 CAN 上接收 GYRO 与 EULR 帧，
 *        执行 21-bit 浮点解码、安装旋转对齐与连续偏航解卷绕。
 *        AtomF3 CAN IMU receiver and continuous yaw unwrapper that decodes 21-bit
 *        packed GYRO and EULR classic CAN frames, applies mounting rotation,
 *        and publishes continuous unwrapped yaw.
 */
class AtomCan
{
 public:
  static constexpr uint32_t CAN_PACK_ID_GYRO =
      1U;  ///< GYRO 帧相对基础 ID 的偏移 / GYRO frame offset from base CAN ID
  static constexpr uint32_t CAN_PACK_ID_EULR =
      3U;  ///< EULR 帧相对基础 ID 的偏移 / EULR frame offset from base CAN ID
  static constexpr uint32_t ENCODER_21_MAX_INT =
      (1U << 21U) - 1U;  ///< 21-bit 无符号满量程 / 21-bit unsigned full scale
  static constexpr size_t RX_RING_SIZE =
      16U;  ///< ISR 接收环形缓冲区容量 / ISR RX ring buffer capacity
  static constexpr size_t RX_RING_MASK =
      RX_RING_SIZE - 1U;  ///< 环形缓冲区掩码 / Ring buffer index mask
  static constexpr float GYRO_RANGE_RAD_S =
      2000.0f * static_cast<float>(LibXR::PI) /
      180.0f;  ///< 陀螺仪量程 (±2000 dps -> rad/s) / Gyro range (rad/s)

  using Param = AtomCanParam;  ///< 参数配置结构体别名 / Parameter struct alias

  /**
   * @brief 构造 AtomCan 模块，注册 CAN 标准帧范围回调并启动接收线程。
   *        Construct AtomCan, register standard-frame CAN range callback, and
   *        start the RX processing thread.
   *
   * @param can_bus 绑定的 CAN 总线引用。 / Bound CAN bus reference.
   * @param ramfs RamFS 实例（用于注册 `atom_can` 诊断命令）。 / RamFS instance.
   * @param param CAN ID、安装旋转与 Topic 配置参数。 / Configuration parameters.
   */
  AtomCan(LibXR::CAN& can_bus, LibXR::RamFS& ramfs, const Param& param = {})
      : can_(std::addressof(can_bus)),
        param_(param),
        rotation_(param.rotation),
        topic_euler_(
            LibXR::Topic::CreateTopic<LibXR::EulerAngle<float>>(param.euler_topic_name)),
        topic_gyro_(
            LibXR::Topic::CreateTopic<Eigen::Matrix<float, 3, 1>>(param.gyro_topic_name)),
        cmd_file_(LibXR::RamFS::CreateFile("atom_can", CommandFunc, this))
  {
    auto rx_callback = LibXR::CAN::Callback::Create(
        [](bool in_isr, AtomCan* self, const LibXR::CAN::ClassicPack& pack)
        { RxCallback(in_isr, self, pack); }, this);
    can_->Register(rx_callback, LibXR::CAN::Type::STANDARD,
                   LibXR::CAN::FilterMode::ID_RANGE, param_.can_id, param_.can_id + 4U);

    ramfs.Add(cmd_file_);
    rx_thread_.Create<AtomCan*>(this, RxThread, "atom_can", param_.task_stack_depth,
                                param_.thread_priority);
  }

  AtomCan(const AtomCan&) = delete;
  AtomCan& operator=(const AtomCan&) = delete;

  /**
   * @brief 查询最近一次有效数据包是否在超时窗口内。
   *        Check whether the latest valid CAN packet is within the timeout window.
   *
   * @return `true` 表示数据流在线，`false` 表示离线。
   *         `true` if the IMU stream is online, `false` otherwise.
   */
  bool IsOnline() const { return online_.load(std::memory_order_acquire); }

  /**
   * @brief 获取距离最近一次有效包的毫秒数；从未收到有效包时返回 `UINT32_MAX`。
   *        Get elapsed milliseconds since the last valid packet, or `UINT32_MAX`.
   *
   * @return 距离最近有效包的毫秒数，或 `UINT32_MAX`。
   *         Elapsed milliseconds since the last valid packet, or `UINT32_MAX`.
   */
  uint32_t GetLastValidAgeMs() const
  {
    if (!has_valid_rx_.load(std::memory_order_acquire))
    {
      return UINT32_MAX;
    }
    return static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds()) -
           last_valid_ms_.load(std::memory_order_acquire);
  }

  /**
   * @brief 监控周期空钩子，保留以适配统一模块接口。
   *        Empty periodic monitor hook for module interface compatibility.
   */
  void OnMonitor() {}

 private:
  /**
   * @brief 将 21-bit 无符号定点数解码为指定范围内的浮点物理量。
   *        Decode a 21-bit unsigned packed value into [min_val, max_val].
   *
   * @param encoded 21-bit 编码值。 / 21-bit encoded unsigned integer.
   * @param min_val 物理量下限。 / Minimum physical value.
   * @param max_val 物理量上限。 / Maximum physical value.
   * @return 解码后的浮点值。 / Decoded floating-point value.
   */
  static float DecodeFloat21(uint32_t encoded, float min_val, float max_val)
  {
    const float norm = static_cast<float>(encoded & ENCODER_21_MAX_INT) /
                       static_cast<float>(ENCODER_21_MAX_INT);
    return min_val + norm * (max_val - min_val);
  }

  /**
   * @brief CAN 接收中断回调：将标准帧写入 SPSC 环形缓冲并唤醒工作线程。
   *        CAN RX callback: push incoming standard frame into SPSC ring and wake worker.
   *
   * @param in_isr 是否位于中断上下文。 / Whether invoked from ISR context.
   * @param self `AtomCan` 实例指针。 / Pointer to the `AtomCan` instance.
   * @param pack 接收到的经典 CAN 帧。 / Received classic CAN frame.
   */
  static void RxCallback(bool in_isr, AtomCan* self, const LibXR::CAN::ClassicPack& pack)
  {
    const uint32_t head = self->rx_head_.load(std::memory_order_relaxed);
    const uint32_t next = (head + 1U) & RX_RING_MASK;
    if (next == self->rx_tail_.load(std::memory_order_acquire))
    {
      self->rx_drop_cnt_.fetch_add(1U, std::memory_order_relaxed);
      return;
    }
    self->rx_ring_[head] = pack;
    self->rx_head_.store(next, std::memory_order_release);
    self->rx_sem_.PostFromCallback(in_isr);
  }

  /**
   * @brief 接收线程入口静态跳板，转发调用 `RunRxLoop()`。
   *        Static receive-thread entry trampoline forwarding to `RunRxLoop()`.
   *
   * @param self `AtomCan` 实例指针。 / Pointer to the `AtomCan` instance.
   */
  static void RxThread(AtomCan* self) { self->RunRxLoop(); }

  /**
   * @brief 处理接收超时离线边沿：复位偏航解卷绕状态并发布零角速度。
   *        Handle offline timeout edge: reset yaw unwrapping and publish zero gyro.
   */
  void HandleOfflineTimeout()
  {
    const bool was_online = online_.exchange(false, std::memory_order_acq_rel);
    if (was_online)
    {
      unwrap_init_ = false;
      Eigen::Matrix<float, 3, 1> zero_gyro = Eigen::Matrix<float, 3, 1>::Zero();
      topic_gyro_.Publish(zero_gyro);
    }
  }

  /**
   * @brief 解码单帧 GYRO 或 EULR CAN 报文，执行安装对齐与连续 Yaw 解卷绕。
   *        Decode a GYRO or EULR CAN frame, align orientation, and unwrap yaw.
   *
   * @param pack 待解析的经典 CAN 帧。 / Classic CAN packet to decode.
   * @param now_us 本次处理的主机微秒时间戳。 / Host microsecond timestamp.
   */
  void ProcessPack(const LibXR::CAN::ClassicPack& pack,
                   LibXR::MicrosecondTimestamp now_us)
  {
    if (pack.id < param_.can_id)
    {
      return;
    }
    const uint32_t pack_type = pack.id - param_.can_id;
    if ((pack_type != CAN_PACK_ID_GYRO) && (pack_type != CAN_PACK_ID_EULR))
    {
      return;
    }

    uint64_t raw64 = 0ULL;
    std::memcpy(&raw64, pack.data, sizeof(raw64));
    const uint32_t d1 = static_cast<uint32_t>(raw64 & 0x1FFFFFULL);
    const uint32_t d2 = static_cast<uint32_t>((raw64 >> 21U) & 0x1FFFFFULL);
    const uint32_t d3 = static_cast<uint32_t>((raw64 >> 42U) & 0x1FFFFFULL);

    bool valid = false;
    if (pack_type == CAN_PACK_ID_GYRO)
    {
      const float gx = DecodeFloat21(d1, -GYRO_RANGE_RAD_S, GYRO_RANGE_RAD_S);
      const float gy = DecodeFloat21(d2, -GYRO_RANGE_RAD_S, GYRO_RANGE_RAD_S);
      const float gz = DecodeFloat21(d3, -GYRO_RANGE_RAD_S, GYRO_RANGE_RAD_S);
      if (std::isfinite(gx) && std::isfinite(gy) && std::isfinite(gz))
      {
        Eigen::Matrix<float, 3, 1> gyro_aligned =
            rotation_ * Eigen::Matrix<float, 3, 1>(gx, gy, gz);
        topic_gyro_.Publish(gyro_aligned, now_us);
        rx_gyro_cnt_.fetch_add(1U, std::memory_order_relaxed);
        valid = true;
      }
    }
    else
    {
      constexpr float PI_F = static_cast<float>(LibXR::PI);
      const float pit = DecodeFloat21(d1, -PI_F, PI_F);
      const float rol = DecodeFloat21(d2, -PI_F, PI_F);
      const float yaw = DecodeFloat21(d3, -PI_F, PI_F);
      if (std::isfinite(pit) && std::isfinite(rol) && std::isfinite(yaw))
      {
        const LibXR::Quaternion<float> q_raw(
            LibXR::EulerAngle<float>(rol, pit, yaw).ToQuaternion());
        const LibXR::Quaternion<float> q_aligned = q_raw * (-rotation_);
        const Eigen::Matrix<float, 3, 1> zyx =
            LibXR::RotationMatrix<float>(q_aligned).ToEulerAngleZYX();
        const float wrapped_yaw = zyx.z();
        if (!unwrap_init_)
        {
          last_wrapped_yaw_ = wrapped_yaw;
          yaw_total_ = wrapped_yaw;
          unwrap_init_ = true;
        }
        else
        {
          const float dyaw = std::remainderf(wrapped_yaw - last_wrapped_yaw_,
                                             static_cast<float>(LibXR::TWO_PI));
          yaw_total_ += dyaw;
          last_wrapped_yaw_ = wrapped_yaw;
        }
        LibXR::EulerAngle<float> euler_out(zyx.x(), zyx.y(), yaw_total_);
        topic_euler_.Publish(euler_out, now_us);
        rx_eulr_cnt_.fetch_add(1U, std::memory_order_relaxed);
        valid = true;
      }
    }

    if (valid)
    {
      const uint32_t now_ms =
          static_cast<uint32_t>(static_cast<uint64_t>(now_us) / 1000ULL);
      last_valid_ms_.store(now_ms, std::memory_order_release);
      has_valid_rx_.store(true, std::memory_order_release);
      online_.store(true, std::memory_order_release);
    }
  }

  /**
   * @brief CAN 接收线程主循环：等待新帧或超时、排空环形缓冲并检查离线超时。
   *        Main RX loop: wait for queued frames, drain ring, and detect offline timeout.
   */
  void RunRxLoop()
  {
    while (true)
    {
      const auto wait_err = rx_sem_.Wait(param_.offline_timeout_ms);
      const auto now_us = LibXR::Timebase::GetMicroseconds();

      bool drained = false;
      while (true)
      {
        const uint32_t tail = rx_tail_.load(std::memory_order_relaxed);
        const uint32_t head = rx_head_.load(std::memory_order_acquire);
        if (tail == head)
        {
          break;
        }
        const LibXR::CAN::ClassicPack pack = rx_ring_[tail];
        rx_tail_.store((tail + 1U) & RX_RING_MASK, std::memory_order_release);
        ProcessPack(pack, now_us);
        drained = true;
      }

      if (((wait_err != LibXR::ErrorCode::OK) && !drained) ||
          (GetLastValidAgeMs() > param_.offline_timeout_ms))
      {
        HandleOfflineTimeout();
      }
    }
  }

  /**
   * @brief RamFS `atom_can` 诊断命令回调，打印在线状态、包龄与收发计数。
   *        RamFS `atom_can` diagnostic callback printing status, age, and counters.
   *
   * @param self `AtomCan` 实例指针。 / Pointer to the `AtomCan` instance.
   * @param argc 参数个数（未使用）。 / Argument count (unused).
   * @param argv 参数列表（未使用）。 / Argument vector (unused).
   * @return 恒返回 `0`。 / Always returns `0`.
   */
  static int CommandFunc(AtomCan* self, int argc, char** argv)
  {
    UNUSED(argc);
    UNUSED(argv);
    LibXR::STDIO::Printf<"online=%d rx_gyro=%lu rx_eulr=%lu rx_drop=%lu age_ms=%lu\r\n">(
        self->IsOnline() ? 1 : 0, static_cast<unsigned long>(self->rx_gyro_cnt_.load()),
        static_cast<unsigned long>(self->rx_eulr_cnt_.load()),
        static_cast<unsigned long>(self->rx_drop_cnt_.load()),
        static_cast<unsigned long>(self->GetLastValidAgeMs()));
    return 0;
  }

  LibXR::CAN* can_;  ///< 绑定的 CAN 外设指针 / Bound CAN peripheral pointer
  Param param_;      ///< 接收器配置参数副本 / Copy of receiver parameters
  LibXR::Quaternion<float> rotation_;  ///< 安装旋转四元数 / Mounting alignment quaternion

  LibXR::Topic topic_euler_;     ///< 解卷绕欧拉角发布 Topic / Euler topic
  LibXR::Topic topic_gyro_;      ///< 对齐角速度发布 Topic / Gyro topic
  LibXR::RamFS::File cmd_file_;  ///< RamFS 诊断命令文件 / RamFS cmd file
  LibXR::Semaphore rx_sem_;      ///< 接收线程唤醒信号量 / RX wake semaphore
  LibXR::Thread rx_thread_;      ///< CAN 接收解析线程 / CAN RX worker thread

  LibXR::CAN::ClassicPack rx_ring_[RX_RING_SIZE]{};  ///< SPSC 环形缓冲 / Ring buffer
  std::atomic<uint32_t> rx_head_{0U};                ///< 环形缓冲写索引 / Ring head index
  std::atomic<uint32_t> rx_tail_{0U};                ///< 环形缓冲读索引 / Ring tail index

  bool unwrap_init_ = false;       ///< 解卷绕初始化标志 / Unwrap initialized flag
  float last_wrapped_yaw_ = 0.0f;  ///< 上一帧包裹偏航角 (rad) / Previous yaw
  float yaw_total_ = 0.0f;         ///< 连续累计偏航角 (rad) / Unwrapped yaw

  // 尾部诊断字段维持固定排列顺序以兼容 SWD 在线偏移观测
  // Tail diagnostic members kept at the end for fixed-offset SWD inspection
  std::atomic<bool> online_{false};        ///< 在线标志 / Online status flag
  std::atomic<bool> has_valid_rx_{false};  ///< 首帧收到标志 / First valid RX flag
  std::atomic<uint32_t> last_valid_ms_{
      0U};  ///< 最近有效帧时间戳 (ms) / Last valid RX timestamp (ms)
  std::atomic<uint32_t> rx_gyro_cnt_{0U};  ///< GYRO 接收帧计数 / GYRO RX count
  std::atomic<uint32_t> rx_eulr_cnt_{0U};  ///< EULR 接收帧计数 / EULR RX count
  std::atomic<uint32_t> rx_drop_cnt_{0U};  ///< 环形缓冲丢帧计数 / Ring drop count
};
