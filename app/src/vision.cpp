#include "logger.hpp"
#include "vision.hpp"
#include "bsp_usart.hpp"
#include "main.h"
#include "ps2_remote.hpp"
#include "user_config.hpp"
#include <algorithm>

namespace vision
{
using pnxtypes::status;
exchange state{};
decoder parser{};

uint32_t rx_errors = 0;
uint32_t tx_errors = 0;
uint32_t claw_errors = 0;

namespace
{
constexpr auto port = uart.instance;
static_assert(port != user_config::rfid_uart.instance, "RFID and vision need separate UARTs");
static_assert(!user_config::remoter_vt03_enabled || port != user_config::vt03_uart.instance,
    "Free the VT03 port first");

bool first = true;

uint32_t claw_pulse_us = open_us;
uint32_t last_claw_move_ms = 0;

constexpr uint32_t claw_step_us = 10;        // 10
constexpr uint32_t claw_step_period_ms = 10; // 16

memory::buffer<96> dma_rx RAM_D1_BSS;

// 单生产者中断，单消费者控制线程。溢出时丢弃积压并暂停运动。
struct chunk
{
    uint32_t stamp;
    unsigned size;
    uint8_t bytes[96];
};

constexpr unsigned slots = 8;
chunk queue[slots]{};
volatile unsigned head = 0;
volatile unsigned tail = 0;
volatile bool overflow = false;

void receive(bsp::usart::handle, uint8_t* data, uint32_t n)
{
    const unsigned next = (head + 1) % slots;
    if (next == tail || n > sizeof(queue[0].bytes))
    {
        overflow = true;
        return;
    }
    auto& part = queue[head];
    part.stamp = HAL_GetTick();
    part.size = n;
    std::memcpy(part.bytes, data, n);
    __DMB();
    head = next;
}

bool write_claw(uint32_t pulse)
{
    if (!claw_enabled || servo::set_pulse_width_us(claw, pulse) != status::ok)
    {
        ++claw_errors;
        return false;
    }
    return true;
}

bool release()
{

    claw_pulse_us = open_us;
    return write_claw(open_us);
}

bool submit(const uint8_t* data, unsigned size)
{
    static bool busy = false;
    static uint32_t since = 0;
    const auto result = bsp::usart::transmit(port, data, size, 0);
    if (result == status::ok)
    {
        busy = false;
        return true;
    }
    const auto now = HAL_GetTick();
    if (!busy)
    {
        busy = true;
        since = now;
    }
    // 最长 15 字节约 1.3 ms，给调度和中断留余量。ACK 和事件由 link 保留。
    if (now - since > 10)
    {
        ++tx_errors;
        if (bsp::usart::abort_tx(port) != status::ok)
        {
            state.pause();
        }
        busy = false;
    }
    return false;
}
} // namespace

status init() noexcept
{
    // 重新配置串口后再选择 DMA 模式。
    auto result = bsp::usart::configure(port, bsp::usart::line_config{115200});
    if (result == status::ok)
    {
        result = bsp::usart::init(uart, bsp::usart::mode::dma);
    }
    if (result == status::ok)
    {
        result =
            bsp::usart::start_rx_to_idle(port, dma_rx, bsp::usart::rx_callback::bind<receive>());
    }
    if (result == status::ok && claw_enabled)
    {
        result = servo::start(claw, open_us);
    }
    return result;
}

void manual_claw(uint16_t pressed, uint16_t held, uint32_t now) noexcept
{
    const bool opening = (held & ps2_remote::button_cross) != 0;
    const bool closing = (held & ps2_remote::button_triangle) != 0;

    // 两键都松开或同时按下，保持当前脉宽
    if (!claw_enabled || opening == closing)
    {
        return;
    }

    if (pressed & (ps2_remote::button_cross | ps2_remote::button_triangle))
    {
        last_claw_move_ms = now;
    }

    const uint32_t target = opening ? open_us : closed_us;

    if (claw_pulse_us == target || now - last_claw_move_ms < claw_step_period_ms)
    {
        // manual_closing = false;
        // closed = close_written;
        // closed_ms = now;
        // loaded = true; // 加的
        return;
        // 不重新写 PWM，保持松开三角键前的最后脉宽
    }
    // else if ((pressed & ps2_remote::button_square) && closed && now - closed_ms >= closing_ms)
    // {
    //     // 方块确认的是夹持物。方向键只调臂，不改变装载状态。
    //     loaded = true;
    // }
    //     return;
    // }

    last_claw_move_ms = now;

    uint32_t next = claw_pulse_us;

    if (next < target)
    {
        next += std::min(claw_step_us, target - next);
    }
    else
    {
        next -= std::min(claw_step_us, next - target);
    }

    if (write_claw(next))
    {
        claw_pulse_us = next;
    }
}

bool update(bool automatic, chassis::mode& mode, chassis::target& target) noexcept
{
    const bool switching = first || automatic != state.automatic;
    first = false;
    unsigned end;
    bool lost;
    {
        TX_INTERRUPT_SAVE_AREA
        TX_DISABLE
        end = head;
        lost = overflow;
        overflow = false;
        if (switching || lost)
        {
            tail = end;
        }
        TX_RESTORE
    }
    const uint32_t now = HAL_GetTick();
    if (switching)
    {
        parser.used = 0;
        state.enter(automatic, now);
        // 切换后不延续手动合爪动作。
    }

    const bool failed = bsp::usart::rx_status(port) != status::ok;
    if (lost || failed)
    {
        parser.used = 0;
        ++rx_errors;
        if (failed)
        {
            (void)bsp::usart::restart_rx(port);
        }
    }

    chassis::target actual{};
    const bool ok = chassis::measure(actual, can_timeout_ms);
    const speed measured{actual.vx, actual.vy, actual.omega};
    state.tick(now, ok && !lost && !failed, opening_ms);

    // 只处理本周期开头已有的块，避免串口流量占满控制线程。
    while (tail != end)
    {
        const auto& part = queue[tail];
        if (!lost && !failed)
        {
            for (unsigned i = 0; i < part.size; ++i)
            {
                parser.push(part.bytes[i], part.stamp,
                    [&](uint16_t id, uint8_t seq, const uint8_t* data, unsigned n)
                    {
#ifdef CAR_LOG_VISION
                        const uint32_t invalid_before = state.invalid;
#endif
                        state.receive(id, seq, data, n, part.stamp, now, max_speed, max_spin,
                            release);
#ifdef CAR_LOG_VISION
                        if (id == 1 && n == 12)
                        {
                            const float applied[]{state.target.vx, state.target.vy,
                                state.target.omega};
                            const float feedback[]{measured.vx, measured.vy, measured.omega};
                            const uint8_t flags =
                                (invalid_before != state.invalid) | (state.automatic << 1) |
                                (state.fault << 2) | (state.tx.mode.active << 3) |
                                (state.stopped << 4) | (ok << 5) | (state.paused << 6);
                            logger::camera_frame(seq, part.stamp, data, applied, feedback, flags);
                        }
#endif
                    });
            }
        }
        __DMB();
        tail = (tail + 1) % slots;
    }

    // state.tx.send(now, ok ? &measured : nullptr, submit);
    constexpr bool speed_test = false;

    // 手动设置需要发送给视觉的模拟速度
    const speed test_speed{
        0.12f,  // vx，前进速度 m/s
        -0.23f, // vy，横移速度 m/s
        0.34f   // omega，旋转速度 rad/s
    };

    if (speed_test)
    {
        // 发送模拟速度
        state.tx.send(now, &test_speed, submit);
    }
    else
    {
        // 正常运行时发送真实编码器反馈
        state.tx.send(now, ok ? &measured : nullptr, submit);
    }

    if (automatic)
    {
        target = {};
        mode = chassis::mode::relax;
        if (state.driving())
        {
            mode = chassis::mode::wheel;
            target.vx = state.target.vx;
            target.vy = state.target.vy;
            target.omega = state.target.omega;
        }
    }
    return automatic;
}
} // namespace vision
