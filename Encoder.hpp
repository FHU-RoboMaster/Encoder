#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 单电机正交编码器采集模块：通过两路 GPIO 四倍频解码并通过 Topic 发布电机数据 / Single-motor quadrature encoder module with dual-GPIO 4x decoding and Topic publishing
depends: []
=== END MANIFEST === */
// clang-format on

#include <atomic>
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>

#include "gpio.hpp"
#include "libxr.hpp"
#include "libxr_assert.hpp"
#include "libxr_def.hpp"
#include "message.hpp"
#include "thread.hpp"
#include "timebase.hpp"

/**
 * @brief 单电机正交编码器采集模块，通过两路 GPIO 双沿中断完成四倍频解码，
 *        并在独立线程中周期计算位置与角速度后通过 Topic 发布。
 *        Single-motor quadrature encoder module that performs 4x decoding via
 *        dual-GPIO edge interrupts and publishes angle and angular speed on a
 *        Topic from a dedicated sampling thread.
 * @note 实例以及传入的 `gpio_a`、`gpio_b` 必须在采样线程和中断运行期间保持有效，
 *       且两路 GPIO 中断回调由本实例独占；两路外部中断须具有相同的抢占优先级
 *       （不得互相抢占）。本模块依赖多线程后端（FreeRTOS / ThreadX / Linux），
 *       不支持裸机（`LIBXR_SYSTEM=None`）；多实例须配置唯一的 `topic_name`。
 *       The instance and both `gpio_a`/`gpio_b` references must outlive the
 *       sampling thread and GPIO interrupts, this instance owns both GPIO
 *       interrupt callbacks exclusively, and both edge interrupts must share
 *       the same preemption priority (must not preempt each other). This module
 *       requires a multi-threaded backend (FreeRTOS / ThreadX / Linux) and does
 *       not support bare-metal (`LIBXR_SYSTEM=None`); each instance must use a
 *       unique `topic_name`.
 */
class Encoder
{
 public:
  /**
   * @brief Topic 发布的单电机编码器数据。
   *        Single-motor encoder data published on the Topic.
   */
  struct Data
  {
    int32_t count = 0;             ///< 累计有符号四倍频计数
                                   ///< Cumulative signed 4x quadrature count
    double angle_rad = 0.0;        ///< 累计输出轴角度（弧度）
                                   ///< Cumulative output-shaft angle in radians
    float speed_rad_s = 0.0F;      ///< 平均角速度（弧度/秒）
                                   ///< Average angular speed in rad/s
    uint32_t sample_time_ms = 0U;  ///< 采样时刻（毫秒）
                                   ///< Monotonic sample timestamp in milliseconds
    uint32_t sequence = 0U;        ///< 单调递增帧序号
                                   ///< Monotonically increasing frame sequence
  };

  /// 电机数据载荷别名 / Alias for the motor data payload
  using MotorData = Data;

  /**
   * @brief 模块配置参数。
   *        Module configuration parameters.
   */
  struct Param
  {
    const char* topic_name;                   ///< 发布的 Topic 名称
                                              ///< Published Topic name
    uint32_t publish_period_ms;               ///< 采样发布周期（毫秒）
                                              ///< Sampling and publish period (ms)
    float counts_per_rev;                     ///< 输出轴每转四倍频计数
                                              ///< 4x counts per output-shaft revolution
    uint32_t task_stack_depth;                ///< 采样线程栈深（字节）
                                              ///< Sampling thread stack depth (bytes)
    LibXR::Thread::Priority thread_priority;  ///< 采样线程优先级
                                              ///< Sampling thread priority
    LibXR::GPIO::Pull gpio_pull;              ///< 编码器引脚上下拉配置
                                              ///< Pull mode for encoder GPIO pins
    bool invert_direction;                    ///< 是否反转计数与速度方向
                                              ///< Whether to invert count and speed sign
  };

  /**
   * @brief 配置两路正交编码器 GPIO 中断，创建 Topic 并启动采样发布线程。
   *        Configure dual quadrature encoder GPIO interrupts, create the Topic,
   *        and start the sampling thread.
   * @param gpio_a 编码器 A 相 GPIO / Encoder channel A GPIO.
   * @param gpio_b 编码器 B 相 GPIO / Encoder channel B GPIO.
   * @param param Topic、采样周期、每转计数、线程与引脚配置 / Topic, period,
   *              counts per revolution, thread, and GPIO configuration.
   */
  Encoder(LibXR::GPIO& gpio_a, LibXR::GPIO& gpio_b,
          const Param& param = {.topic_name = "encoder",
                                .publish_period_ms = 5,
                                .counts_per_rev = 1050.0F,
                                .task_stack_depth = 768,
                                .thread_priority = LibXR::Thread::Priority::HIGH,
                                .gpio_pull = LibXR::GPIO::Pull::UP,
                                .invert_direction = false})
      : gpio_a_(gpio_a),
        gpio_b_(gpio_b),
        publish_period_ms_(param.publish_period_ms),
        counts_per_rev_(param.counts_per_rev),
        invert_direction_(param.invert_direction),
        data_topic_(LibXR::Topic::CreateTopic<Data>(ValidateTopicName(param.topic_name)))
  {
    REQUIRE(publish_period_ms_ > 0U);
    REQUIRE(std::isfinite(counts_per_rev_) && counts_per_rev_ > 0.0F);
    REQUIRE(param.task_stack_depth > 0U);

    const LibXR::GPIO::Configuration config = {
        LibXR::GPIO::Direction::FALL_RISING_INTERRUPT, param.gpio_pull};
    const auto cfg_a = gpio_a_.SetConfig(config);
    REQUIRE(cfg_a == LibXR::ErrorCode::OK);
    const auto cfg_b = gpio_b_.SetConfig(config);
    REQUIRE(cfg_b == LibXR::ErrorCode::OK);

    // Disable both interrupts before sampling the initial phase and registering
    // callbacks so an already-enabled EXTI line cannot fire mid-initialization.
    const auto dis_a = gpio_a_.DisableInterrupt();
    REQUIRE(dis_a == LibXR::ErrorCode::OK);
    const auto dis_b = gpio_b_.DisableInterrupt();
    REQUIRE(dis_b == LibXR::ErrorCode::OK);

    last_state_.store(ReadPhase(), std::memory_order_release);

    const auto cb_a =
        gpio_a_.RegisterCallback(LibXR::GPIO::Callback::Create(&Encoder::OnEdge, this));
    REQUIRE(cb_a == LibXR::ErrorCode::OK);
    const auto cb_b =
        gpio_b_.RegisterCallback(LibXR::GPIO::Callback::Create(&Encoder::OnEdge, this));
    REQUIRE(cb_b == LibXR::ErrorCode::OK);

    const auto irq_a = gpio_a_.EnableInterrupt();
    REQUIRE(irq_a == LibXR::ErrorCode::OK);
    const auto irq_b = gpio_b_.EnableInterrupt();
    REQUIRE(irq_b == LibXR::ErrorCode::OK);

    thread_.Create(this, ThreadFunc, param.topic_name, param.task_stack_depth,
                   param.thread_priority);
  }

  Encoder(const Encoder&) = delete;
  Encoder(Encoder&&) = delete;
  Encoder& operator=(const Encoder&) = delete;
  Encoder& operator=(Encoder&&) = delete;

  /**
   * @brief 获取本模块发布数据的 Topic 引用。
   *        Get the Topic published by this module.
   * @return 电机编码器数据 Topic 引用 / Reference to the encoder data Topic.
   */
  LibXR::Topic& DataTopic() { return data_topic_; }

  /**
   * @brief 原子读取当前累计有符号四倍频计数（可在任意线程或中断中调用）。
   *        Atomically read the current cumulative signed 4x quadrature count
   *        (safe from any thread or ISR).
   * @return 当前有符号计数值 / Current signed count value.
   */
  [[nodiscard]] int32_t GetCount() const
  {
    const uint32_t modular_count = count_.load(std::memory_order_relaxed);
    return std::bit_cast<int32_t>(modular_count);
  }

  /**
   * @brief 原子清零累计计数并重置速度差分基准（无锁，支持多线程/ISR 并发调用）。
   *        Reset the cumulative count to zero and signal the sampling thread to
   *        reset its speed-differentiation baseline (lock-free; safe to call
   *        concurrently from any thread or ISR).
   * @note 不重置发布帧的 `sequence` 序号。
   *       Does not reset the published frame `sequence` counter.
   */
  void Reset()
  {
    // Bracket zeroing with active_resets_ and reset_epoch_ so the sampling
    // thread never pairs a pre-reset count with a post-reset epoch or
    // differentiates across a concurrent reset.
    active_resets_.fetch_add(1U, std::memory_order_acq_rel);
    std::atomic_thread_fence(std::memory_order_release);
    count_.store(0U, std::memory_order_release);
    reset_epoch_.fetch_add(1U, std::memory_order_release);
    active_resets_.fetch_sub(1U, std::memory_order_release);
  }

  /**
   * @brief 根据前后两拍 AB 相状态计算单步四倍频增量。
   *        Decode one 4x quadrature step from the previous and current AB phases.
   * @param prev_state 上一拍相位 `(A << 1) | B` / Previous phase `(A << 1) | B`.
   * @param new_state 当前拍相位 `(A << 1) | B` / Current phase `(A << 1) | B`.
   * @param invert_direction 是否反转方向 / Whether to invert the direction sign.
   * @return `-1`、`0` 或 `+1` / `-1`, `0`, or `+1`.
   */
  static constexpr int8_t DecodeTransition(uint8_t prev_state, uint8_t new_state,
                                           bool invert_direction = false)
  {
    constexpr int8_t TRANSITION_TABLE[16] = {0,  +1, -1, 0,  -1, 0,  0,  +1,
                                             +1, 0,  0,  -1, 0,  -1, +1, 0};
    const uint8_t index =
        static_cast<uint8_t>(((prev_state & 0x03U) << 2U) | (new_state & 0x03U));
    const int8_t step = TRANSITION_TABLE[index];
    return invert_direction ? static_cast<int8_t>(-step) : step;
  }

  /**
   * @brief 由累计计数与时间间隔计算一帧电机角度与角速度数据（可脱离硬件测试）。
   *        Compute one frame of shaft angle and angular speed from encoder counts
   *        and elapsed time (usable for hardware-free testing).
   * @param current_count 当前累计有符号计数 / Current cumulative signed count.
   * @param previous_count 上一帧累计有符号计数 / Previous cumulative signed count.
   * @param has_previous 是否存在有效的上一帧基准 / Whether previous_count is valid.
   * @param dt_seconds 与上一帧之间的时间间隔（秒） / Elapsed time since previous sample
   * (s).
   * @param counts_per_rev 输出轴每转四倍频计数 / 4x counts per output-shaft revolution.
   * @param sample_time_ms 采样时刻（毫秒） / Sample timestamp in milliseconds.
   * @param sequence 帧序号 / Frame sequence number.
   * @return 计算得到的电机编码器数据 / Computed encoder data frame.
   */
  static Data ComputeData(int32_t current_count, int32_t previous_count,
                          bool has_previous, float dt_seconds, float counts_per_rev,
                          uint32_t sample_time_ms, uint32_t sequence)
  {
    Data data{};
    data.count = current_count;
    data.sample_time_ms = sample_time_ms;
    data.sequence = sequence;

    if (!std::isfinite(counts_per_rev) || counts_per_rev <= 0.0F)
    {
      return data;
    }

    const double radians_per_count = LibXR::TWO_PI / static_cast<double>(counts_per_rev);
    data.angle_rad = static_cast<double>(current_count) * radians_per_count;

    if (has_previous && std::isfinite(dt_seconds) && dt_seconds > 0.0F)
    {
      // Unsigned subtraction preserves the modular delta when the 32-bit counter wraps.
      // Map the modular result back to the signed range so reverse motion stays
      // negative across both INT32_MIN and INT32_MAX boundaries.
      const uint32_t modular_delta =
          static_cast<uint32_t>(current_count) - static_cast<uint32_t>(previous_count);
      const int64_t count_delta =
          modular_delta <= static_cast<uint32_t>(std::numeric_limits<int32_t>::max())
              ? static_cast<int64_t>(modular_delta)
              : static_cast<int64_t>(modular_delta) - (INT64_C(1) << 32);

      data.speed_rad_s =
          static_cast<float>(static_cast<double>(count_delta) * radians_per_count /
                             static_cast<double>(dt_seconds));
    }

    return data;
  }

 private:
  static const char* ValidateTopicName(const char* topic_name)
  {
    REQUIRE(topic_name != nullptr && topic_name[0] != '\0');
    REQUIRE(LibXR::Topic::Find(topic_name) == nullptr);
    return topic_name;
  }

  uint32_t ReadPhase()
  {
    const uint32_t a = gpio_a_.Read() ? 1U : 0U;
    const uint32_t b = gpio_b_.Read() ? 1U : 0U;
    return (a << 1U) | b;
  }

  static void OnEdge(bool in_isr, Encoder* self)
  {
    UNUSED(in_isr);
    const uint32_t new_state = self->ReadPhase();
    const uint32_t prev_state =
        self->last_state_.exchange(new_state, std::memory_order_relaxed);
    const int8_t step =
        DecodeTransition(static_cast<uint8_t>(prev_state),
                         static_cast<uint8_t>(new_state), self->invert_direction_);
    if (step != 0)
    {
      self->count_.fetch_add(static_cast<uint32_t>(static_cast<int32_t>(step)),
                             std::memory_order_relaxed);
    }
  }

  void SampleAndPublish()
  {
    constexpr uint32_t MAX_SAMPLE_RETRIES = 4U;

    LibXR::MicrosecondTimestamp now_us{};
    int32_t count = 0;
    uint32_t epoch_before = 0U;
    uint32_t epoch_after = 0U;
    bool clean_sample = false;

    for (uint32_t attempt = 0U; attempt < MAX_SAMPLE_RETRIES; ++attempt)
    {
      epoch_before = reset_epoch_.load(std::memory_order_acquire);
      const uint32_t active_before = active_resets_.load(std::memory_order_acquire);
      now_us = LibXR::Timebase::GetMicroseconds();
      count = GetCount();
      std::atomic_thread_fence(std::memory_order_acquire);
      const uint32_t active_after = active_resets_.load(std::memory_order_relaxed);
      epoch_after = reset_epoch_.load(std::memory_order_relaxed);

      if (active_before == 0U && active_after == 0U && epoch_before == epoch_after)
      {
        clean_sample = true;
        break;
      }
    }

    if (!clean_sample || epoch_before != observed_reset_epoch_)
    {
      has_previous_ = false;
      previous_count_ = 0;
      last_sample_time_ = {};
      observed_reset_epoch_ = epoch_after;
    }

    const float dt_seconds =
        has_previous_ ? (now_us - last_sample_time_).ToSecondf() : 0.0F;
    const uint32_t sample_time_ms =
        static_cast<uint32_t>(static_cast<uint64_t>(now_us) / 1000ULL);

    Data data = ComputeData(count, previous_count_, has_previous_, dt_seconds,
                            counts_per_rev_, sample_time_ms, sequence_++);

    if (clean_sample)
    {
      previous_count_ = count;
      last_sample_time_ = now_us;
      has_previous_ = true;
    }
    else
    {
      has_previous_ = false;
    }

    data_topic_.Publish(data);
  }

  static void ThreadFunc(Encoder* self)
  {
    LibXR::MillisecondTimestamp wakeup = LibXR::Thread::GetTime();
    while (true)
    {
      self->SampleAndPublish();
      LibXR::Thread::SleepUntil(wakeup, self->publish_period_ms_);
    }
  }

  LibXR::GPIO& gpio_a_;
  LibXR::GPIO& gpio_b_;
  uint32_t publish_period_ms_ = 5U;
  float counts_per_rev_ = 1050.0F;
  bool invert_direction_ = false;

  std::atomic<uint32_t> count_{0U};
  std::atomic<uint32_t> last_state_{0U};
  std::atomic<uint32_t> active_resets_{0U};
  std::atomic<uint32_t> reset_epoch_{0U};

  LibXR::Topic data_topic_;
  int32_t previous_count_ = 0;
  LibXR::MicrosecondTimestamp last_sample_time_{};
  uint32_t observed_reset_epoch_ = 0U;
  uint32_t sequence_ = 0U;
  bool has_previous_ = false;
  LibXR::Thread thread_;
};
