#pragma once

#include "chassis.hpp"
#include "exchange.hpp"
#include "servo.hpp"
#include "tuning.hpp"

namespace vision
{
// F407 C 板外壳的三针 UART1 对应芯片 USART6。
inline constexpr auto uart = bsp::peripherals::usart6;

// 首次联调先只看帧和轮速。按本车空载实测结果填入微秒数，再启动夹爪。
// 独立于 tuning::servos，防止单关节调试模式选中夹爪。
inline constexpr bool claw_enabled = true;
inline constexpr uint32_t open_us = 1700;
inline constexpr uint32_t closed_us = 1140;

inline constexpr uint32_t opening_ms = 350;
inline constexpr servo::config claw{bsp::peripherals::tim1, bsp::pwm::channel::ch3, 500, 2500,
    servo::servo_role::gripper, 0, 0, 0};
static_assert(!claw_enabled || (open_us >= claw.min_pulse_us && open_us <= claw.max_pulse_us &&
                                   closed_us >= claw.min_pulse_us &&
                                   closed_us <= claw.max_pulse_us && open_us != closed_us),
    "Set the two measured gripper pulse widths before enabling it");

// 自动模式独立限速。架空先试正负方向，逐步调高。原手动限速保持不变。
inline constexpr float max_speed = 0.7f; // 平移合速度，m/s
inline constexpr float max_spin = 4.0f;  // rad/s
inline constexpr uint32_t can_timeout_ms = tuning::feedback_timeout_ms;

// 在调试器里查看，写入者只有控制线程。
extern exchange state;
extern decoder parser;

extern uint32_t rx_errors;
extern uint32_t tx_errors;
extern uint32_t claw_errors;

pnxtypes::status init() noexcept;
void manual_claw(uint16_t pressed, uint16_t held, uint32_t now) noexcept;

// 每个控制周期调用一次。返回 true 时必须跳过全部手动控制，含机械臂和模式键。
// 调用方先处理 RFID 权限和 SELECT，再传入当前模式。
bool update(bool automatic, chassis::mode& mode, chassis::target& target) noexcept;
} // namespace vision
