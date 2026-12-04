# Encoder

## 1. 模块作用 / Purpose

`Encoder` 是一个面向 XRobot / LibXR 的单头文件（`Encoder.hpp`）单电机正交编码器采集模块。模块通过两路 `LibXR::GPIO` 的双沿外部中断回调完成四倍频解码，并在独立线程中按固定周期采样累计计数、换算输出轴角度与角速度，通过一个 `LibXR::Topic` 发布 `Encoder::Data`。

`Encoder` is a header-only (`Encoder.hpp`) single-motor quadrature encoder module for XRobot / LibXR. It performs 4x quadrature decoding in dual-edge interrupt callbacks on two `LibXR::GPIO` channels, samples the accumulated count periodically in a dedicated thread, computes output-shaft angle and angular speed, and publishes `Encoder::Data` on one `LibXR::Topic`.

模块实例与绑定的 `gpio_a`、`gpio_b` 必须在采样线程和外部中断运行期间保持有效，且两路 GPIO 的中断回调由本实例独占。需要采集多台电机时，在工程配置中声明多个 `Encoder` 实例，分别为其绑定各自的 GPIO 引脚对与唯一的 `topic_name`。

The module instance and bound `gpio_a` and `gpio_b` references must outlive the sampling thread and external interrupts, and each instance owns both GPIO interrupt callbacks exclusively. For multi-motor systems, declare one `Encoder` instance per motor with distinct GPIO pairs and unique `topic_name` values.

---

## 2. 解码原理与运动学换算 / Decoding and Kinematics

| 项目 / Item | 行为 / Behavior |
| --- | --- |
| 解码方式 / Decoding mode | A/B 两相双沿触发四倍频状态机（相位 `(A << 1) \| B`，16 态查表）/ Dual-edge 4x quadrature state table on phase `(A << 1) \| B` |
| 正向序列 / Forward sequence | `00 -> 01 -> 11 -> 10 -> 00`（每步 `+1`；`invert_direction = true` 时为 `-1`）/ `+1` per edge (`-1` when `invert_direction = true`) |
| 角度换算 / Angle conversion | `angle_rad = count * (2 * pi / counts_per_rev)`（`double` 精度）/ `double`-precision cumulative radians |
| 角速度换算 / Speed conversion | `speed_rad_s = delta_count * (2 * pi / counts_per_rev) / dt_s`，采用微秒时间基实际间隔 `dt_s` / Exact microsecond `dt_s` differentiation |
| 32 位回绕保护 / 32-bit wraparound | 计数差值按无符号模减再映射回有符号范围，跨越 `INT32_MAX`/`INT32_MIN` 不跳变 / Unsigned modular delta remapped to signed range across `INT32_MAX`/`INT32_MIN` |
| 并发清零 / Lock-free `Reset()` | 原子清零计数，并通过活跃计数与版本号（`active_resets_` / `reset_epoch_`）协同采样线程跳过跨清零差分，避免速度尖峰 / Atomically zeroes count and coordinates with the sampler via `active_resets_` and `reset_epoch_` so concurrent resets never produce speed spikes |

`counts_per_rev` 为**输出轴**每转对应的四倍频总计数：若编码器单圈线数为 `PPR`、减速比为 `R`，则 `counts_per_rev = PPR * R * 4`（例如 11 线编码器 + 1:23.86 减速箱约对应 `1050.0F`）。

`counts_per_rev` is the total 4x quadrature count per **output-shaft** revolution: for an encoder with `PPR` lines per motor revolution and gearbox ratio `R`, set `counts_per_rev = PPR * R * 4`.

---

## 3. 构造接口 / Constructor

```cpp
Encoder(LibXR::GPIO& gpio_a, LibXR::GPIO& gpio_b,
        const Param& param = {.topic_name = "encoder",
                              .publish_period_ms = 5,
                              .counts_per_rev = 1050.0F,
                              .task_stack_depth = 768,
                              .thread_priority = LibXR::Thread::Priority::HIGH,
                              .gpio_pull = LibXR::GPIO::Pull::UP,
                              .invert_direction = false});
```

### 依赖参数 / Dependencies

- `gpio_a` (`LibXR::GPIO&`)：编码器 A 相引脚，由模块配置为双沿外部中断并注册回调。
- `gpio_b` (`LibXR::GPIO&`)：编码器 B 相引脚，由模块配置为双沿外部中断并注册回调。

- `gpio_a` (`LibXR::GPIO&`): Encoder channel A pin, configured for both-edge interrupts by the module.
- `gpio_b` (`LibXR::GPIO&`): Encoder channel B pin, configured for both-edge interrupts by the module.

### 配置参数 / Configuration (`Encoder::Param`)

| 字段 / Field | 默认值 / Default | 说明 / Description |
| --- | --- | --- |
| `topic_name` | `"encoder"` | 发布的 Topic 名称（同时作为采样线程名），须非空且实例唯一 / Published Topic name (also used as thread name); non-empty and unique per instance |
| `publish_period_ms` | `5` | 采样与发布周期（ms），须 `> 0` / Sampling and publish period (ms), must be `> 0` |
| `counts_per_rev` | `1050.0F` | 输出轴每转四倍频总计数，须为有限正数 / Total 4x counts per output-shaft revolution; finite and `> 0` |
| `task_stack_depth` | `768` | 采样线程栈深度（字节），须 `> 0` / Sampling thread stack depth (bytes), must be `> 0` |
| `thread_priority` | `LibXR::Thread::Priority::HIGH` | 采样线程优先级 / Sampling thread priority |
| `gpio_pull` | `LibXR::GPIO::Pull::UP` | A/B 两相引脚上下拉配置（`NONE` / `UP` / `DOWN`）/ Pull mode applied to both GPIO pins |
| `invert_direction` | `false` | 为 `true` 时反转累计计数、角度与角速度符号 / Inverts the sign of count, angle, and angular speed when `true` |

构造函数会：

- 通过 `REQUIRE` 校验参数有效性与 `param.topic_name` 唯一性（若同名 Topic 已存在或参数非法则进入致命错误），随后创建 `LibXR::Topic`。
- 将 `gpio_a`、`gpio_b` 配置为 `FALL_RISING_INTERRUPT` 与 `param.gpio_pull`，先禁用两路中断，采样初始 AB 相位并注册中断回调，最后使能两路中断（任一步骤失败触发 `REQUIRE`）。
- 创建以 `param.topic_name` 命名的周期采样线程。

The constructor:

- Validates parameters and `param.topic_name` uniqueness with `REQUIRE` (entering the fatal error handler on invalid arguments or duplicate topic names), then creates the `LibXR::Topic`.
- Configures `gpio_a` and `gpio_b` with `FALL_RISING_INTERRUPT` and `param.gpio_pull`, disables both interrupts, samples the initial AB phase, registers edge callbacks, and enables both interrupts (any failure triggers `REQUIRE`).
- Starts the periodic sampling thread named `param.topic_name`.

---

## 4. Topic 数据 / Topic Data

| Topic | 方向 / Direction | 类型 / Type | 默认名 / Default | 内容 / Contents |
| --- | --- | --- | --- | --- |
| `topic_name` | Publish | `Encoder::Data`（别名 `Encoder::MotorData`） | `"encoder"` | `count`、`angle_rad`、`speed_rad_s`、`sample_time_ms`、`sequence` |

### 载荷字段 / Payload Fields (`Encoder::Data`)

| 字段 / Field | 类型 / Type | 说明 / Description |
| --- | --- | --- |
| `count` | `int32_t` | 累计有符号四倍频计数 / Cumulative signed 4x quadrature count |
| `angle_rad` | `double` | 累计输出轴角度（rad）/ Cumulative output-shaft angle in radians |
| `speed_rad_s` | `float` | 本周期平均角速度（rad/s）/ Average angular speed over the sample interval (rad/s) |
| `sample_time_ms` | `uint32_t` | LibXR 单调采样时刻（ms）/ LibXR monotonic sample timestamp (ms) |
| `sequence` | `uint32_t` | 单调递增帧序号 / Monotonically increasing frame sequence number |

启动后的首帧以及调用 `Reset()` 后的首帧不存在上一帧差分基准，此时 `angle_rad` 正常输出、`speed_rad_s` 为 `0.0F`。Topic 回调运行在采样线程中，订阅方应尽快返回以免影响下一次周期唤醒。

The first sample after startup or `Reset()` has no prior baseline and reports `speed_rad_s = 0.0F` while keeping `angle_rad` valid. Topic callbacks execute in the sampling thread and should return promptly so periodic wakeups stay on schedule.

---

## 5. 运行时接口与脱离硬件计算 / Runtime API and Hardware-Free Helpers

运行时成员函数：

Runtime methods:

- `DataTopic()`：返回发布的 `LibXR::Topic&` 引用 / Returns the published `LibXR::Topic&`.
- `GetCount()`：原子读取当前累计有符号计数，可在任意线程或中断中调用 / Atomically reads the current signed count; safe from any thread or ISR.
- `Reset()`：无锁清零累计计数并通知采样线程重置速度差分基准，可在任意线程或中断上下文并发调用，不重置 `sequence` / Lock-free reset of the cumulative count and speed-differentiation baseline; safe to call concurrently from any thread or ISR without resetting `sequence`.

静态纯函数可脱离硬件直接用于算法校验与单元测试：

Static pure helpers support hardware-free unit testing:

```cpp
#include "Encoder.hpp"

constexpr int8_t step = Encoder::DecodeTransition(0b00, 0b01, false);  // +1
Encoder::Data sample = Encoder::ComputeData(
    /*current_count=*/250, /*previous_count=*/0, /*has_previous=*/true,
    /*dt_seconds=*/0.005F, /*counts_per_rev=*/1050.0F,
    /*sample_time_ms=*/5, /*sequence=*/1);
```

---

## 6. 配置示例 / Configuration Example

### XRobot 1.0 (`User/xrobot.yaml`) — 单电机 / Single Motor

```yaml
modules:
  - module: FHU-RoboMaster/Encoder
    id: encoder_0
    args:
      - gpio_a: encoder_a
      - gpio_b: encoder_b
      - param:
          topic_name: "encoder"
          publish_period_ms: 5
          counts_per_rev: 1050.0F
          task_stack_depth: 768
          thread_priority: LibXR::Thread::Priority::HIGH
          gpio_pull: LibXR::GPIO::Pull::UP
          invert_direction: false
```

### 多电机扩展 / Multi-Motor Example

需要四轮底盘等多路编码器时，声明多个实例并确保各自 `id`、GPIO 引脚与 `topic_name` 唯一：

For multi-wheel chassis or multiple motors, declare one instance per motor with unique `id`, GPIO pairs, and `topic_name`:

```yaml
modules:
  - module: FHU-RoboMaster/Encoder
    id: encoder_left
    args:
      - gpio_a: enc_l_a
      - gpio_b: enc_l_b
      - param:
          topic_name: "encoder_left"
          publish_period_ms: 5
          counts_per_rev: 1050.0F
          task_stack_depth: 768
          thread_priority: LibXR::Thread::Priority::HIGH
          gpio_pull: LibXR::GPIO::Pull::UP
          invert_direction: false
  - module: FHU-RoboMaster/Encoder
    id: encoder_right
    args:
      - gpio_a: enc_r_a
      - gpio_b: enc_r_b
      - param:
          topic_name: "encoder_right"
          publish_period_ms: 5
          counts_per_rev: 1050.0F
          task_stack_depth: 768
          thread_priority: LibXR::Thread::Priority::HIGH
          gpio_pull: LibXR::GPIO::Pull::UP
          invert_direction: true
```

### 直接 C++ 构造 / Direct C++ Instantiation

```cpp
#include "Encoder.hpp"

static Encoder encoder_0(
    encoder_a, encoder_b,
    {.topic_name = "encoder",
     .publish_period_ms = 5,
     .counts_per_rev = 1050.0F,
     .task_stack_depth = 768,
     .thread_priority = LibXR::Thread::Priority::HIGH,
     .gpio_pull = LibXR::GPIO::Pull::UP,
     .invert_direction = false});
```

---

## 7. 依赖与硬件要求 / Dependencies and Hardware Requirements

- **XRobot 模块依赖**：无（`depends: []`）。
- **LibXR 平台与服务依赖**：要求支持多线程的后端（FreeRTOS / ThreadX / Linux），不支持裸机后端（`LIBXR_SYSTEM=None`，其 `Thread::Create()` 会同步阻塞且不返回）。BSP 须先初始化 `LibXR::Timebase` 与线程平台（`LibXR::PlatformInit()`），并通过 `XR_REGISTER` 注册两路 `LibXR::GPIO`（例如 `XR_REGISTER(encoder_a, LibXR::GPIO)` 与 `XR_REGISTER(encoder_b, LibXR::GPIO)`）。
- **外部中断线与优先级约束**：在 STM32 等按引脚编号复用 EXTI 线的 MCU 上，避免将两个不同端口的同号引脚（如 `PA0` 与 `PB0`）同时用作外部中断输入；两路 EXTI 须已在 NVIC 中使能且配置相同的抢占优先级（不得互相抢占），以确保四倍频相位状态转移有序。
- **信号完整性与频率上限**：GPIO 软件中断解码适用于中低速电机编码器；高速编码器或长线缆场景需核对边缘中断频率是否造成 CPU 过载，必要时增加硬件 RC 滤波或改用硬件定时器的正交编码器模式。
- **生命期与多实例约束**：模块实例不可拷贝/移动，须具有静态生命期；每个实例须配置唯一的 `topic_name`（重复名称会在构造期触发 `REQUIRE`；该名称同时用作 FreeRTOS 线程名，建议长度简洁以适配 `configMAX_TASK_NAME_LEN`）。

- **XRobot module dependencies**: None (`depends: []`).
- **LibXR platform and runtime dependencies**: Requires a multi-threaded backend (FreeRTOS / ThreadX / Linux); bare-metal (`LIBXR_SYSTEM=None`) is unsupported because `Thread::Create()` runs synchronously and never returns. The BSP must initialize `LibXR::Timebase` and threading (`LibXR::PlatformInit()`) first, and register two `LibXR::GPIO` objects with `XR_REGISTER`.
- **EXTI line and priority constraints**: On MCUs whose EXTI lines are shared by pin index (such as STM32), pins with the same pin number across ports (e.g., `PA0` and `PB0`) cannot both use external interrupts simultaneously. Both EXTI IRQs must be enabled in the NVIC with the same preemption priority (must not preempt each other) so 4x phase transitions stay ordered.
- **Signal integrity and edge rate**: Software GPIO-interrupt decoding targets low-to-medium edge rates; high-speed encoders or long harnesses require verifying interrupt load and adding RC filtering or switching to hardware timer encoder mode when needed.
- **Lifetime and multi-instance**: The module is non-copyable/non-movable and must have static lifetime. Each instance must use a unique `topic_name` (duplicates trigger `REQUIRE` during construction; the name is also passed as the thread name, so keep it within `configMAX_TASK_NAME_LEN`).

计数始终为零或方向/速度异常时的常见排查项：编码器供电与共地、A/B 相电平是否需要上拉（`gpio_pull`）、STM32 EXTI 中断使能状态/同号引脚冲突/抢占优先级一致性、`invert_direction` 符号配置，以及 `counts_per_rev` 是否按 `PPR * 减速比 * 4` 准确设置。

Common diagnostic checks when counts stay zero or direction/speed readings look wrong: encoder power and common ground, pull-up requirement (`gpio_pull`), EXTI IRQ enable/pin-number conflicts/preemption priority parity, `invert_direction` sign, and whether `counts_per_rev` matches `PPR * gear_ratio * 4`.
