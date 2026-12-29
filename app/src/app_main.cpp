#include "logger.hpp"
#include "chassis.hpp"
#include "control_mode.hpp"
#include "vision.hpp"
#include "tuning.hpp"

#include "attitude.hpp"
#include "bsp_dwt.hpp"
#include "constrains.hpp"

#include "main.h"

#include "ps2_remote.hpp"
#include "remoter.hpp"
#include "tx_api.h"
#include "user_config.hpp"

#include "bsp_pwm.hpp"
#include "servo.hpp"
#include <algorithm>
#include "led.hpp"
#include "arm.hpp"
#include <cstring>
#include "arm_bench.hpp"

#include "stair.hpp"

volatile bool whole_arm = true;
volatile uint8_t arm_index = 0;

volatile float arm_x = tuning::arm.x0_mm;
volatile float arm_y = tuning::arm.y0_mm;

namespace
{
constexpr uint32_t remote_priority = 4;
constexpr uint32_t control_priority = 5;
constexpr ULONG control_stack_size = 4096;
TX_THREAD control_thread{};

alignas(8) uint8_t control_stack[control_stack_size]{};

// 启动时订阅一次，之后只有底盘控制线程访问。两次发布之间复用最近的有效姿态。
struct heading_hold
{
    msg::subscriber<imu::attitude::state> input{};
    imu::attitude::state sample{};
    float reference = 0.0f;
    bool locked = false;

    void apply(chassis::target& target, bool enabled) noexcept
    {
        const uint32_t previous_ms = sample.received_ms;
        const bool updated = input.read(sample) == pnxtypes::status::ok;
        // 最新值订阅可能跳过离线帧，跨采样中断不能沿用恢复前的目标。
        if (updated && sample.received_ms - previous_ms > tuning::heading_timeout_ms)
        {
            locked = false;
        }
        const float kp = tuning::heading_kp;
        if (!enabled || target.omega != 0.0f || !std::isfinite(kp) || kp <= 0.0f ||
            !sample.online || sample.stage != imu::attitude::phase::running ||
            HAL_GetTick() - sample.received_ms > tuning::heading_timeout_ms ||
            !std::isfinite(sample.yaw))
        {
            locked = false;
            return;
        }

        // 转向回中或姿态恢复时，以此刻的航向为准，避免拉回旧角度。
        if (!locked)
        {
            if (!updated)
            {
                return;
            }
            reference = sample.yaw;
            locked = true;
            return;
        }
        const float error = math::wrap(reference - sample.yaw, -math::pi, math::pi);
        target.omega = math::limit_abs(kp * error, tuning::body_max_omega);
    }
};

heading_hold heading{};

constexpr uint8_t servo_count =
    static_cast<uint8_t>(sizeof(tuning::servos) / sizeof(tuning::servos[0]));

// 只在灯色变化时写一次：WS2812 是阻塞 SPI，
// 1 kHz 循环里每帧写会拖垮控制周期。手动绿灯，自动蓝灯。
struct led_state
{
    bool automatic = false;
    bool valid = false;
};

void update_led(led_state& state, bool automatic) noexcept
{
    if (state.valid && state.automatic == automatic)
    {
        return;
    }

    state.automatic = automatic;
    state.valid = true;
    (void)led::on(automatic ? led::color::blue : led::color::green);
}

float decelerate(float current, float target, float max_delta) noexcept
{
    if (std::fabs(target) >= std::fabs(current))
    {
        return target;
    }
    if (current > target)
    {
        return std::max(current - max_delta, target);
    }
    if (current < target) // 负数减小绝对值是加
    {
        return std::min(current + max_delta, target);
    }
    return current;
}

bool solve_and_write(float x, float y, arm::pose& out) noexcept
{
    // 1. 工作半径限制
    // const float r = std::sqrt(x * x + y * y);
    // if (r > tuning::arm.reach_max_mm || r < tuning::arm.reach_min_mm)
    // {
    //     return false;
    // }

    // 2. 逆解
    if (!arm::inverse(x, y, tuning::arm.l1_mm, tuning::arm.l3_mm, tuning::arm.c_rad,
            tuning::arm.elbow_up, out))
    {
        return false;
    }

    // 3. 舵机限位
    const auto& s1 = tuning::servos[0];
    const auto& s2 = tuning::servos[1];

    float pwm1 = s1.zero_pulse_us + (out.q1 - s1.zero_angle_rad) * s1.us_per_rad;
    float pwm2 = s2.zero_pulse_us + (out.theta2 - s2.zero_angle_rad) * s2.us_per_rad;

    if (pwm1 < s1.min_pulse_us || pwm1 > s1.max_pulse_us || pwm2 < s2.min_pulse_us ||
        pwm2 > s2.max_pulse_us)
    {
        return false;
    }

    // 4. 输出舵机
    if (servo::set_angle(s1, out.q1) != pnxtypes::status::ok)
    {
        return false;
    }

    return servo::set_angle(s2, out.theta2) == pnxtypes::status::ok;
}

pnxtypes::status init_servos() noexcept
{
    for (const auto& output : tuning::servos)
    {
        auto result = servo::start(output, static_cast<uint32_t>(output.zero_pulse_us));

        if (result != pnxtypes::status::ok)
        {
            return result;
        }
    }
    return pnxtypes::status::ok;
}

void run_control(ULONG)
{
#ifdef CAR_LOG
    logger::state.control_started = 1;
#endif
    // uint8_t bench = 0;
    // chassis::mode latched = chassis::mode::relax;
    control::mode driving{};

    // 机械臂：整臂 / 单舵机

    arm::pose pose{};
    bool have_pose = false;
    float joint_angle[servo_count]{tuning::servos[0].zero_angle_rad,
        tuning::servos[1].zero_angle_rad};

    bool resetting = false;
    uint32_t reset_ms = 0;
    uint32_t last_arm_move_ms = 0; // 求问等等

    uint16_t last_buttons = 0;
    bool wait_neutral = true;
    uint32_t last_auto_ms = 0;
    led_state ui{};
    chassis::target drive_target{};

    update_led(ui, driving.automatic);

    for (;;)
    {
#ifdef CAR_LOG
        ++logger::state.loops;
        logger::state.stage = logger::fetch;
#endif
        const bool can_ready = chassis::service_can(HAL_GetTick());
        if (!can_ready)
        {
            vision::state.pause();
            // latched = chassis::mode::relax;
            wait_neutral = true;
            last_auto_ms = HAL_GetTick();
            // if (stair::automatic())
            // {
            //     stair::stop_auto();
            // }
        }
        uint32_t stamp = 0;
        bool valid = false;
        const auto remote = ps2_remote::fetch(stamp, valid);
        const uint32_t now = HAL_GetTick();
        const bool fresh = valid && now - stamp <= user_config::remoter::offline_timeout_ms;

        // 手柄掉线只暂停手动控制，不改写自动/手动和手动档位；
        // 自动模式不依赖手柄，档位留给操作者，重连后回中即可恢复。
        if (!fresh)
        {
            wait_neutral = true;
        }
        // 上电、手柄重连、自动结束后先等新样本回中，再允许新的按键沿。
        if (fresh && now - last_auto_ms > 120 && remote.buttons == 0 && remote.right_x == 0 &&
            remote.right_y == 0 && remote.left_x == 0)
        {
            wait_neutral = false;
        }
        const bool permitted = remotes::enabled();
        const uint16_t buttons = fresh && permitted ? remote.buttons : 0;
        const uint16_t edges = static_cast<uint16_t>(buttons & ~last_buttons);
        const bool select_pressed =
            (edges & ps2_remote::button_select) && (driving.automatic || !wait_neutral);

        if (driving.update(permitted, select_pressed, false))
        {
            heading.locked = false;
            drive_target = {};
            resetting = false;
            wait_neutral = true;
            last_auto_ms = now;
        }
        // 切换当帧禁止 START、换档和机械臂操作。手动恢复必须先松键、回中。
        const bool automatic = driving.automatic;
        const bool online = fresh && permitted && !automatic;
        if (!online)
        {
            resetting = false;
        }

        const uint16_t pressed = online ? edges : 0;

#ifdef CAR_LOG
        logger::input(now, stamp, buttons, edges, valid, fresh, wait_neutral, online, remote,
            last_auto_ms);
#endif
        //         // 台阶模式：START 进入调试；调试中再按 START 启动自动。
        //         if (online && (pressed & ps2_remote::button_start) != 0)
        //         {
        //             if (!stair::active())
        //             {
        //                 stair::enter_debug();
        //             }
        //             else if (!stair::automatic() && stair::begin_auto(now))
        //             {
        //                 wait_neutral = true;
        //                 last_auto_ms = now;
        //             }
        //         }

        //         chassis::mode now_mode = chassis::mode::relax;
        //         chassis::target target{};

        //         // ── 台阶模式：调试手动 / 一键自动 ────────────────────────────────────
        //         if (stair::active())
        //         {
        //             if (stair::automatic())
        //             {
        //                 if (stair::update_auto(now, target) == stair::result::running)
        //                 {
        //                     now_mode = chassis::mode::wheel;
        //                 }
        //                 else
        //                 {
        //                     stair::stop_auto();
        //                     target = {};
        //                     wait_neutral = true;
        //                     last_auto_ms = now;
        //                 }
        //             }
        //             else if (online)
        //             {
        //                 stair::manual(buttons, now);
        //                 now_mode = chassis::mode::wheel;
        //                 target.vx = std::clamp(remote.right_x * tuning::body_max_velocity,
        //                     -tuning::stair.debug_velocity_max, tuning::stair.debug_velocity_max);
        //                 target.vy = std::clamp(remote.right_y * tuning::body_max_velocity,
        //                     -tuning::stair.debug_velocity_max, tuning::stair.debug_velocity_max);
        //                 target.omega = std::clamp(remote.left_x * tuning::body_max_omega,
        //                     -tuning::stair.debug_omega_max, tuning::stair.debug_omega_max);
        //             }

        //             stair::debug.target_vx = target.vx;
        //             stair::debug.target_vy = target.vy;
        //             stair::debug.target_omega = target.omega;

        //             update_led(ui, stair::automatic());
        //             chassis::select(0);
        //             chassis::set(now_mode);
        //             chassis::command(target);
        //             chassis::update();

        //             chassis::target actual{};
        //             const bool speed_ok = chassis::measure(actual, 30);
        //             stair::debug.speed_valid = speed_ok ? 1 : 0;
        //             if (speed_ok)
        //             {
        //                 stair::debug.speed_vx = actual.vx;
        //                 stair::debug.speed_vy = actual.vy;
        //                 stair::debug.speed_omega = actual.omega;
        //             }

        //             last_buttons = buttons;
        // #ifdef CAR_LOG
        //             logger::state.last_complete_cycles = DWT->CYCCNT;
        //             ++logger::state.completed;
        //             logger::state.stage = logger::sleeping;
        // #endif
        //             tx_thread_sleep(1);
        //             continue;
        //         }
        chassis::mode now_mode = chassis::mode::relax;
        chassis::target target{};
        if (vision::update(automatic, now_mode, target))
        {
            // 视觉全零帧和 Stop 必须保持零速。
            const bool translating = target.vx != 0.0f || target.vy != 0.0f;
            heading.apply(target, can_ready && now_mode == chassis::mode::wheel && translating &&
                                      !vision::state.timed_out);
            update_led(ui, automatic);
            // chassis::select(bench);
            chassis::set(now_mode);
            chassis::command(target);
            chassis::update();
            last_buttons = buttons;
#ifdef CAR_LOG
            logger::state.last_complete_cycles = DWT->CYCCNT;
            ++logger::state.completed;
            logger::state.stage = logger::sleeping;
#endif
            tx_thread_sleep(1);
            continue;
        }

        // ── 底盘：L1 循环 relax -> 台架 -> 整车 -> relax ────────────────────
        // if ((pressed & ps2_remote::button_l1) != 0)
        // {
        //     latched = (latched == chassis::mode::relax)      ? chassis::mode::velocity
        //               : (latched == chassis::mode::velocity) ? chassis::mode::wheel
        //                                                      : chassis::mode::relax;
        //     bench = 0;
        // }

        // // ── 台架：L2 切换待测电机 ──────────────────────────────────────────
        // if ((pressed & ps2_remote::button_l2) != 0 && latched == chassis::mode::velocity)
        // {
        //     bench = static_cast<uint8_t>((bench + 1) % tuning::wheel_count);
        // }

        // ── 机械臂：R1 切整臂/单舵机，R2 单舵机模式下换舵机 ────────────────
        if ((pressed & ps2_remote::button_r1) != 0)
        {
            whole_arm = !whole_arm;

            // 进单舵机模式时接管当前姿态，否则第一下会把臂拽回中位。
            if (!whole_arm && have_pose)
            {
                joint_angle[0] = pose.q1;
                joint_angle[1] = pose.theta2;
            }
        }

        if ((pressed & ps2_remote::button_r2) != 0 && !whole_arm)
        {
            arm_index = static_cast<uint8_t>((arm_index + 1) % servo_count);
        }

        // ── 底盘指令 ──────────────────────────────────────────────────────
        if (online)
        {
            now_mode = chassis::mode::wheel;
            target.vx = remote.right_x * tuning::body_max_velocity;
            target.vy = remote.right_y * tuning::body_max_velocity;
            target.omega = remote.left_x * tuning::body_max_omega;

            stair::manual(buttons, now);

            vision::manual_claw(pressed, buttons, now);
            // vision::manual_claw(pressed, buttons, now);
            const bool up = (buttons & ps2_remote::button_up) != 0;
            const bool down = (buttons & ps2_remote::button_down) != 0;
            const bool left = (buttons & ps2_remote::button_left) != 0;
            const bool right = (buttons & ps2_remote::button_right) != 0;

            if ((pressed & ps2_remote::button_circle) != 0)
            {
                resetting = true;
                reset_ms = now;
            }
            if (resetting && now - reset_ms >= tuning::arm.reset_period_ms)
            {
                const auto& base = tuning::servos[0];
                const auto& elbow = tuning::servos[1];

                uint32_t b = TIM1->CCR1;
                uint32_t e = TIM1->CCR2;

                if (b < tuning::arm.reset_base_us)
                {
                    b = std::min(b + tuning::arm.reset_step_us, tuning::arm.reset_base_us);
                }
                else if (b > tuning::arm.reset_base_us)
                {
                    b = std::max(b - tuning::arm.reset_step_us, tuning::arm.reset_base_us);
                }

                if (e < tuning::arm.reset_elbow_us)
                {
                    e = std::min(e + tuning::arm.reset_step_us, tuning::arm.reset_elbow_us);
                }
                else if (e > tuning::arm.reset_elbow_us)
                {
                    e = std::max(e - tuning::arm.reset_step_us, tuning::arm.reset_elbow_us);
                }

                (void)servo::set_pulse_width_us(base, b);
                (void)servo::set_pulse_width_us(elbow, e);
                reset_ms = now;

                if (b == tuning::arm.reset_base_us && e == tuning::arm.reset_elbow_us)
                {
                    resetting = false;
                }

                const float q1 = base.zero_angle_rad +
                                 (static_cast<float>(b) - base.zero_pulse_us) / base.us_per_rad;
                const float theta2 =
                    elbow.zero_angle_rad +
                    (static_cast<float>(e) - elbow.zero_pulse_us) / elbow.us_per_rad;
                const float phi = theta2 - tuning::arm.c_rad;

                arm_x = tuning::arm.l1_mm * std::cos(q1) + tuning::arm.l3_mm * std::cos(phi);
                arm_y = tuning::arm.l1_mm * std::sin(q1) + tuning::arm.l3_mm * std::sin(phi);

                pose.q1 = q1;
                pose.theta2 = theta2;
                have_pose = true;
                joint_angle[0] = q1;
                joint_angle[1] = theta2;
            }
            if (whole_arm)
            {
                const uint16_t arm_keys = ps2_remote::button_up | ps2_remote::button_down |
                                          ps2_remote::button_left | ps2_remote::button_right;

                if ((buttons & arm_keys) != 0 &&
                    ((pressed & arm_keys) != 0 ||
                        now - last_arm_move_ms >= tuning::arm.step_period_ms))
                {
                    last_arm_move_ms = now;

                    float nx = arm_x;
                    float ny = arm_y;
                    const float step = tuning::arm.step_mm;

                    if (up)
                    {
                        ny += step;
                    }
                    if (down)
                    {
                        ny -= step;
                    }
                    if (left)
                    {
                        nx += step;
                    }
                    if (right)
                    {
                        nx -= step;
                    }

                    // nx = std::clamp(nx, tuning::arm.x_min_mm, tuning::arm.x_max_mm);
                    // ny = std::clamp(ny, tuning::arm.y_min_mm, tuning::arm.y_max_mm);

                    arm::pose solved{};
                    if (solve_and_write(nx, ny, solved))
                    {
                        arm_x = nx;
                        arm_y = ny;
                        pose = solved;
                        have_pose = true;
                    }
                }
            }
            else
            {
                const float step = tuning::calib_step_deg * 0.01745329f;
                bool jogged = false;

                if ((pressed & ps2_remote::button_up) != 0)
                {
                    joint_angle[arm_index] += step;
                    jogged = true;
                }
                if ((pressed & ps2_remote::button_down) != 0)
                {
                    joint_angle[arm_index] -= step;
                    jogged = true;
                }

                if (jogged)
                {
                    const auto& s = tuning::servos[arm_index];
                    auto& angle = joint_angle[arm_index];

                    const float a =
                        s.zero_angle_rad + (s.min_pulse_us - s.zero_pulse_us) / s.us_per_rad;
                    const float b =
                        s.zero_angle_rad + (s.max_pulse_us - s.zero_pulse_us) / s.us_per_rad;

                    angle = std::clamp(angle, std::min(a, b), std::max(a, b));

                    (void)servo::set_angle(s, angle);
                }
            }
        }

        update_led(ui, automatic);

        // chassis::select(bench);
        chassis::set(now_mode);
        heading.apply(target, can_ready && now_mode == chassis::mode::wheel);

        if (now_mode == chassis::mode::wheel)
        {
            const float linear_delta = tuning::body_linear_decel * tuning::control_period_s;
            const float angular_delta = tuning::body_angular_decel * tuning::control_period_s;

            drive_target.vx = target.vx;
            drive_target.vy = target.vy;
            // drive_target.vx = decelerate(drive_target.vx, target.vx, linear_delta);
            // drive_target.vy = decelerate(drive_target.vy, target.vy, linear_delta);
            drive_target.omega = target.omega; // 旋转不做减速缓冲
            // drive_target.omega = decelerate(drive_target.omega, target.omega, angular_delta);

            chassis::command(drive_target);
        }
        else
        {
            drive_target = {};
            chassis::command(target);
        }

        chassis::update();

        last_buttons = buttons;
#ifdef CAR_LOG
        logger::state.last_complete_cycles = DWT->CYCCNT;
        ++logger::state.completed;
        logger::state.stage = logger::sleeping;
#endif
        tx_thread_sleep(1);
    }
}
} // namespace

extern "C" void app_start()
{
    // arm_bench::start();
    // return;

    (void)bsp::dwt::init();
#ifdef CAR_LOG
    logger::initialize(bsp::dwt::state.cpu_freq_hz);
#endif

#ifdef CAR_LOG
    logger::mark(logger::chassis_init);
#endif
    if (const auto result = chassis::init(); result != pnxtypes::status::ok)
    {
#ifdef CAR_LOG
        logger::state.error = static_cast<uint32_t>(result);
#endif
        Error_Handler();
        return;
    }

#ifdef CAR_LOG
    logger::mark(logger::servos);
#endif
    if (const auto result = init_servos(); result != pnxtypes::status::ok) // 初始化给的是中位
    {
#ifdef CAR_LOG
        logger::state.error = static_cast<uint32_t>(result);
#endif
        Error_Handler();
        return;
    }
#ifdef CAR_LOG
    logger::mark(logger::stairs);
#endif
    if (const auto result = stair::init(); result != pnxtypes::status::ok)
    {
#ifdef CAR_LOG
        logger::state.error = static_cast<uint32_t>(result);
#endif
        Error_Handler();
        return;
    }
#ifdef CAR_LOG
    logger::mark(logger::camera);
#endif
    if (const auto result = vision::init(); result != pnxtypes::status::ok)
    {
#ifdef CAR_LOG
        logger::state.error = static_cast<uint32_t>(result);
#endif
        Error_Handler();
        return;
    }
#ifdef CAR_LOG
    logger::mark(logger::create_ps2);
#endif
    if (const auto result = ps2_remote::start(remote_priority); result != pnxtypes::status::ok)
    {
#ifdef CAR_LOG
        logger::state.error = static_cast<uint32_t>(result);
#endif
        Error_Handler();
        return;
    }

#if USER_AHRS_DEVICE == 1
    // IMU 未就绪时保留原速度控制，启动失败也不阻塞底盘。
    if (imu::start_bmi088() == pnxtypes::status::ok)
    {
        heading.input = imu::attitude::output.subscribe();
    }
#endif

#ifdef CAR_LOG
    logger::mark(logger::create_control);
#endif
    if (const auto created = tx_thread_create(&control_thread, const_cast<CHAR*>("chassis"),
            run_control, 0, control_stack, sizeof(control_stack), control_priority,
            control_priority, TX_NO_TIME_SLICE, TX_AUTO_START);
        created != TX_SUCCESS)
    {
#ifdef CAR_LOG
        logger::state.error = created;
#endif
        Error_Handler();
    }
#ifdef CAR_LOG
    else
    {
        logger::mark(logger::created);
    }
#endif
}
