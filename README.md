# Encoder

## 1. 模块作用 / Purpose

`Encoder` 是单电机正交编码器采集模块，以单头文件（`Encoder.hpp`）实现。模块通过两路 `LibXR::GPIO` 的双沿中断回调执行四倍频解码，并在独立线程中按固定周期读取计数、换算输出轴角度与角速度，随后通过一个 `LibXR::Topic` 发布 `Encoder::Data`。

`Encoder` is a header-only (`Encoder.hpp`) single-motor quadrature encoder module. It performs 4x quadrature decoding through dual-edge interrupt callbacks on two `LibXR::GPIO` channels, samples the accumulated count periodically in a dedicated thread, computes shaft angle and angular speed, and publishes `Encoder::Data` on one `LibXR::Topic`.

模块实例与传入的 `gpio_a`、`gpio_b` 必须在采样线程和 GPIO 中断运行期间保持有效，且两路 GPIO 的中断回调由本实例独占。需要多路电机时，可在配置中声明多个 `Encoder` 实例，分别为其绑定各自的 GPIO 与唯一的 `topic_name`。

The module instance and the bound `gpio_a` and `gpio_b` references must outlive the sampling thread and interrupts, and each instance owns both GPIO interrupt callbacks exclusively. For multi-motor systems, declare multiple `Encoder` instances with distinct GPIO pairs and unique `topic_name` values.

## 2. 构造接口 / Constructor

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

依赖参数（由 BSP 通过 `XR_REGISTER` 提供，无默认值）/ Dependency parameters (provided by the BSP via `XR_REGISTER`, no defaults):

- `gpio_a` (`LibXR::GPIO&`)：编码器 A 相引脚，由模块配置为双沿触发中断并注册回调 / Channel A pin, configured by the module for both-edge interrupts.
- `gpio_b` (`LibXR::GPIO&`)：编码器 B 相引脚，由模块配置为双沿触发中断并注册回调 / Channel B pin, configured by the module for both-edge interrupts.

配置参数（`Encoder::Param`）/ Configuration parameters (`Encoder::Param`):

- `topic_name`（默认 `"encoder"`）：发布的 Topic 名称，必须非空且在每个实例间唯一 / Published Topic name; must be non-empty and unique per instance.
- `publish_period_ms`（默认 `5`）：采样与发布周期（毫秒），必须大于零 / Sampling and publish period in milliseconds; must be greater than zero.
- `counts_per_rev`（默认 `1050.0F`）：输出轴每转对应的四倍频总计数，必须为有限正数 / Total 4x quadrature counts per output-shaft revolution; must be finite and positive.
- `task_stack_depth`（默认 `768`）：采样线程栈深（字节），必须大于零 / Sampling thread stack depth in bytes; must be greater than zero.
- `thread_priority`（默认 `LibXR::Thread::Priority::HIGH`）：采样线程优先级 / Sampling thread priority.
- `gpio_pull`（默认 `LibXR::GPIO::Pull::UP`）：A/B 引脚上下拉模式 / Pull configuration applied to both GPIO pins.
- `invert_direction`（默认 `false`）：为 `true` 时反转累计计数与角速度符号 / Inverts the sign of accumulated counts and angular speed when `true`.

## 3. Topic

| Topic | 方向 / Direction | 类型 / Type | 含义 / Meaning |
| --- | --- | --- | --- |
| `param.topic_name`（默认 `encoder`） | 发布 / Publish | `Encoder::Data` | 单电机累计计数 `count`、累计角度 `angle_rad`（rad）、角速度 `speed_rad_s`（rad/s）、采样时间 `sample_time_ms`（ms）与序号 `sequence` / Single-motor cumulative `count`, cumulative `angle_rad` (rad), angular speed `speed_rad_s` (rad/s), `sample_time_ms` (ms), and `sequence` |

首帧或调用 `Reset()` 后的首帧没有上一帧差分基准，此时 `speed_rad_s` 输出 `0.0F`。Topic 回调运行在采样线程中，订阅方回调应尽快返回。

The first sample after startup or `Reset()` has no previous baseline and reports `speed_rad_s = 0.0F`. Topic callbacks execute in the sampling thread and should return promptly.

## 4. 配置示例 / Configuration Example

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

## 5. 依赖与硬件 / Dependencies and Hardware

- 依赖 / Dependencies：仅依赖 `LibXR`（`depends: []`）/ `LibXR` only (`depends: []`).
- 硬件要求 / Hardware requirements：
  - BSP 须先完成 LibXR 时间基准（`Timebase`）与线程平台（`PlatformInit`）初始化 / The BSP must initialize LibXR `Timebase` and threading (`PlatformInit`) before constructing `Encoder`.
  - BSP 须注册两路支持双沿外部中断的 `LibXR::GPIO` 对象（如 `XR_REGISTER(encoder_a, LibXR::GPIO)` 与 `XR_REGISTER(encoder_b, LibXR::GPIO)`），并确保中断线已使能且未与其他外部中断冲突 / The BSP must register two `LibXR::GPIO` objects supporting both-edge external interrupts and ensure their EXTI lines are enabled without conflict.
  - `counts_per_rev` 需按实际编码器线数、减速比与四倍频系数核算后再用于速度环整定 / Verify `counts_per_rev` against encoder PPR, gearbox ratio, and 4x decoding before tuning control loops.
