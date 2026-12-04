#include "Encoder.hpp"

#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <mutex>
#include <thread>
#include <vector>

#include "libxr.hpp"

namespace
{

void Check(bool condition, const char* expr, int line)
{
  if (!condition)
  {
    std::fprintf(stderr, "encoder_test failed at line %d: %s\n", line, expr);
    std::fflush(stderr);
    std::_Exit(1);
  }
}

#define CHECK(expr) Check((expr), #expr, __LINE__)

bool Near(double actual, double expected, double tolerance)
{
  return std::fabs(actual - expected) <= tolerance;
}

class MockGPIO final : public LibXR::GPIO
{
 public:
  enum class Op : uint8_t
  {
    SET_CONFIG,
    DISABLE_IRQ,
    READ,
    ENABLE_IRQ
  };

  struct Event
  {
    int id;
    Op op;
  };

  MockGPIO(int id, std::vector<Event>* log) : id_(id), log_(log) {}

  void SetLevel(bool level) { level_.store(level, std::memory_order_release); }

  void TriggerEdge()
  {
    if (irq_enabled_.load(std::memory_order_acquire))
    {
      callback_.Run(true);
    }
  }

  bool Read() override
  {
    Record(Op::READ);
    return level_.load(std::memory_order_acquire);
  }

  void Write(bool value) override { SetLevel(value); }

  LibXR::ErrorCode EnableInterrupt() override
  {
    Record(Op::ENABLE_IRQ);
    irq_enabled_.store(true, std::memory_order_release);
    return LibXR::ErrorCode::OK;
  }

  LibXR::ErrorCode DisableInterrupt() override
  {
    Record(Op::DISABLE_IRQ);
    irq_enabled_.store(false, std::memory_order_release);
    return LibXR::ErrorCode::OK;
  }

  LibXR::ErrorCode SetConfig(Configuration config) override
  {
    last_config_ = config;
    Record(Op::SET_CONFIG);
    return LibXR::ErrorCode::OK;
  }

  void StopRecording() { recording_.store(false, std::memory_order_release); }

  Configuration LastConfig() const { return last_config_; }

 private:
  void Record(Op op)
  {
    if (log_ != nullptr && recording_.load(std::memory_order_acquire))
    {
      log_->push_back({id_, op});
    }
  }

  int id_ = 0;
  std::vector<Event>* log_ = nullptr;
  std::atomic<bool> recording_{true};
  std::atomic<bool> level_{false};
  std::atomic<bool> irq_enabled_{false};
  Configuration last_config_{Direction::INPUT, Pull::NONE};
};

void TestDecodeTransition()
{
  // Expected 4x quadrature state transition table for (prev << 2) | next.
  constexpr int8_t EXPECTED[16] = {0,  +1, -1, 0,  -1, 0,  0,  +1,
                                   +1, 0,  0,  -1, 0,  -1, +1, 0};

  for (uint8_t prev = 0U; prev < 4U; ++prev)
  {
    for (uint8_t next = 0U; next < 4U; ++next)
    {
      const uint8_t idx = static_cast<uint8_t>((prev << 2U) | next);
      CHECK(Encoder::DecodeTransition(prev, next, false) == EXPECTED[idx]);
      CHECK(Encoder::DecodeTransition(prev, next, true) ==
            static_cast<int8_t>(-EXPECTED[idx]));
    }
  }
}

void TestComputeData()
{
  // First frame without previous baseline: valid angle, zero speed.
  const Encoder::Data first =
      Encoder::ComputeData(250, 0, false, 0.005F, 1000.0F, 5U, 0U);
  CHECK(first.count == 250);
  CHECK(first.sample_time_ms == 5U);
  CHECK(first.sequence == 0U);
  CHECK(Near(first.angle_rad, LibXR::TWO_PI * 0.25, 1e-9));
  CHECK(first.speed_rad_s == 0.0F);

  // Normal forward motion: +250 counts over 0.05 s at 1000 cpr => 5 rev/s = 10*pi rad/s.
  const Encoder::Data forward =
      Encoder::ComputeData(500, 250, true, 0.05F, 1000.0F, 55U, 1U);
  CHECK(Near(forward.angle_rad, LibXR::TWO_PI * 0.5, 1e-9));
  CHECK(Near(forward.speed_rad_s, LibXR::TWO_PI * 5.0, 1e-3));

  // Wraparound across INT32_MAX -> INT32_MIN (+4 counts).
  const int32_t max_i32 = std::numeric_limits<int32_t>::max();
  const int32_t wrapped_fwd = static_cast<int32_t>(static_cast<uint32_t>(max_i32) + 4U);
  const Encoder::Data wrap_pos =
      Encoder::ComputeData(wrapped_fwd, max_i32, true, 0.01F, 400.0F, 100U, 2U);
  CHECK(Near(wrap_pos.speed_rad_s, LibXR::TWO_PI * 1.0, 1e-3));

  // Reverse wraparound across INT32_MIN -> INT32_MAX (-4 counts).
  const int32_t min_i32 = std::numeric_limits<int32_t>::min();
  const int32_t wrapped_rev = static_cast<int32_t>(static_cast<uint32_t>(min_i32) - 4U);
  const Encoder::Data wrap_neg =
      Encoder::ComputeData(wrapped_rev, min_i32, true, 0.01F, 400.0F, 110U, 3U);
  CHECK(Near(wrap_neg.speed_rad_s, -LibXR::TWO_PI * 1.0, 1e-3));

  // Invalid counts_per_rev or dt_seconds <= 0 yield zero outputs safely.
  const Encoder::Data bad_cpr = Encoder::ComputeData(100, 0, true, 0.01F, 0.0F, 120U, 4U);
  CHECK(bad_cpr.angle_rad == 0.0);
  CHECK(bad_cpr.speed_rad_s == 0.0F);

  const Encoder::Data nan_cpr = Encoder::ComputeData(
      100, 0, true, 0.01F, std::numeric_limits<float>::quiet_NaN(), 125U, 5U);
  CHECK(nan_cpr.angle_rad == 0.0);
  CHECK(nan_cpr.speed_rad_s == 0.0F);

  const Encoder::Data zero_dt =
      Encoder::ComputeData(100, 0, true, 0.0F, 1000.0F, 130U, 6U);
  CHECK(Near(zero_dt.angle_rad, LibXR::TWO_PI * 0.1, 1e-9));
  CHECK(zero_dt.speed_rad_s == 0.0F);
}

void StepQuadrature(MockGPIO& gpio_a, MockGPIO& gpio_b, uint8_t& phase, bool forward)
{
  static constexpr uint8_t FWD_SEQ[4] = {0b00U, 0b01U, 0b11U, 0b10U};
  uint8_t idx = 0U;
  for (uint8_t i = 0U; i < 4U; ++i)
  {
    if (FWD_SEQ[i] == phase)
    {
      idx = i;
      break;
    }
  }
  const uint8_t next_idx = forward ? static_cast<uint8_t>((idx + 1U) & 0x03U)
                                   : static_cast<uint8_t>((idx + 3U) & 0x03U);
  const uint8_t next_phase = FWD_SEQ[next_idx];
  const bool a_changed = ((phase ^ next_phase) & 0b10U) != 0U;
  gpio_a.SetLevel((next_phase & 0b10U) != 0U);
  gpio_b.SetLevel((next_phase & 0b01U) != 0U);
  phase = next_phase;
  if (a_changed)
  {
    gpio_a.TriggerEdge();
  }
  else
  {
    gpio_b.TriggerEdge();
  }
}

void TestRuntimeAndConcurrentReset()
{
  static std::vector<MockGPIO::Event> init_log;
  static MockGPIO gpio_a(0, &init_log);
  static MockGPIO gpio_b(1, &init_log);
  gpio_a.SetLevel(false);
  gpio_b.SetLevel(false);

  static Encoder encoder(gpio_a, gpio_b,
                         {.topic_name = "enc_test",
                          .publish_period_ms = 2U,
                          .counts_per_rev = 400.0F,
                          .task_stack_depth = 16384U,
                          .thread_priority = LibXR::Thread::Priority::MEDIUM,
                          .gpio_pull = LibXR::GPIO::Pull::UP,
                          .invert_direction = false});
  gpio_a.StopRecording();
  gpio_b.StopRecording();

  // Verify initialization ordering: SetConfig -> DisableInterrupt -> Read ->
  // EnableInterrupt.
  size_t last_set_cfg = 0U;
  size_t last_disable = 0U;
  size_t first_read = std::numeric_limits<size_t>::max();
  size_t first_enable = std::numeric_limits<size_t>::max();
  for (size_t i = 0U; i < init_log.size(); ++i)
  {
    switch (init_log[i].op)
    {
      case MockGPIO::Op::SET_CONFIG:
        last_set_cfg = i;
        break;
      case MockGPIO::Op::DISABLE_IRQ:
        last_disable = i;
        break;
      case MockGPIO::Op::READ:
        if (first_read == std::numeric_limits<size_t>::max())
        {
          first_read = i;
        }
        break;
      case MockGPIO::Op::ENABLE_IRQ:
        if (first_enable == std::numeric_limits<size_t>::max())
        {
          first_enable = i;
        }
        break;
      default:
        break;
    }
  }
  CHECK(last_set_cfg < last_disable);
  CHECK(last_disable < first_read);
  CHECK(first_read < first_enable);
  CHECK(gpio_a.LastConfig().direction == LibXR::GPIO::Direction::FALL_RISING_INTERRUPT);
  CHECK(gpio_b.LastConfig().pull == LibXR::GPIO::Pull::UP);

  struct ObserveState
  {
    std::mutex mutex;
    Encoder::Data latest{};
    uint32_t frames = 0U;
    uint32_t last_seq = 0U;
    bool has_seq = false;
    bool seq_monotonic = true;
    bool negative_spike = false;
    bool check_no_negative_spike = false;
  };

  static ObserveState obs;
  static auto topic_cb = LibXR::Topic::Callback::Create(
      [](bool, ObserveState* state, Encoder::Data& data)
      {
        std::lock_guard<std::mutex> lock(state->mutex);
        if (state->has_seq && data.sequence != state->last_seq + 1U)
        {
          state->seq_monotonic = false;
        }
        state->has_seq = true;
        state->last_seq = data.sequence;
        state->latest = data;
        state->frames++;
        if (state->check_no_negative_spike && data.speed_rad_s < -1e-3F)
        {
          state->negative_spike = true;
        }
      },
      &obs);
  encoder.DataTopic().RegisterCallback(topic_cb);

  // Step 40 quadrature edges forward and confirm count and published data.
  uint8_t phase = 0U;
  for (int i = 0; i < 40; ++i)
  {
    StepQuadrature(gpio_a, gpio_b, phase, true);
  }
  CHECK(encoder.GetCount() == 40);

  bool saw_40 = false;
  for (int i = 0; i < 100; ++i)
  {
    {
      std::lock_guard<std::mutex> lock(obs.mutex);
      if (obs.frames > 0U && obs.latest.count == 40)
      {
        CHECK(Near(obs.latest.angle_rad, LibXR::TWO_PI * 0.1, 1e-9));
        saw_40 = true;
        break;
      }
    }
    LibXR::Thread::Sleep(2);
  }
  CHECK(saw_40);

  // Stress concurrent forward counting and Reset(): speed must never produce a
  // spurious negative spike from pairing a pre-reset count with a post-reset sample.
  {
    std::lock_guard<std::mutex> lock(obs.mutex);
    obs.negative_spike = false;
    obs.check_no_negative_spike = true;
  }

  std::atomic<bool> stop_stress{false};
  std::thread resetter(
      [&]()
      {
        while (!stop_stress.load(std::memory_order_relaxed))
        {
          encoder.Reset();
          std::this_thread::yield();
        }
      });

  for (int round = 0; round < 150; ++round)
  {
    for (int step = 0; step < 20; ++step)
    {
      StepQuadrature(gpio_a, gpio_b, phase, true);
    }
    LibXR::Thread::Sleep(1);
  }

  stop_stress.store(true, std::memory_order_relaxed);
  resetter.join();

  // Wait for a few clean samples after stress ends.
  LibXR::Thread::Sleep(20);

  {
    std::lock_guard<std::mutex> lock(obs.mutex);
    CHECK(obs.frames > 10U);
    CHECK(obs.seq_monotonic);
    CHECK(!obs.negative_spike);
  }
}

}  // namespace

int main()
{
  LibXR::PlatformInit();
  TestDecodeTransition();
  TestComputeData();
  TestRuntimeAndConcurrentReset();
  std::printf("encoder_test passed\n");
  std::fflush(stdout);
  std::_Exit(0);
}
