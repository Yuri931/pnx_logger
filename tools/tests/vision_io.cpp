// 在主机上运行实际 vision.cpp。只替代串口、时钟、按键、底盘和舵机。
#include "chassis.hpp"
#include "exchange.hpp"
#include <cassert>
#include <cstdio>

using pnxtypes::status;
static uint32_t tick = 0;
static bool feedback = true;
static bool pwm_ok = true;
static bool busy = false;
static unsigned aborts = 0;
static uint32_t HAL_GetTick() { return tick; }
bool chassis::measure(target&, uint32_t) noexcept { return feedback; }
#define __DMB()
#define TX_INTERRUPT_SAVE_AREA
#define TX_DISABLE
#define TX_RESTORE
#define RAM_D1_BSS
namespace memory { template <unsigned N> struct buffer { uint8_t bytes[N]; }; }
struct Port { unsigned instance; };
namespace user_config
{
constexpr Port rfid_uart{1}, vt03_uart{6};
constexpr bool remoter_vt03_enabled = false;
}
namespace vision
{
constexpr Port uart{6};
constexpr bool claw_enabled = true;
constexpr unsigned claw = 0, open_us = 1700, closed_us = 1140;
constexpr unsigned opening_ms = 350, can_timeout_ms = 30;
constexpr float max_speed = 0.7f, max_spin = 4;
}
namespace servo
{
status start(unsigned, unsigned) { return status::ok; }
status set_pulse_width_us(unsigned, unsigned) { return pwm_ok ? status::ok : status::error; }
}
namespace ps2_remote
{
constexpr uint16_t button_triangle = 0x1000, button_cross = 0x4000, button_square = 0x8000;
constexpr uint16_t button_up = 16, button_right = 32, button_down = 64, button_left = 128;
}
namespace bsp::usart
{
using handle = unsigned;
struct line_config { unsigned baud; };
enum class mode { dma };
struct rx_callback { template <auto Fn> static auto bind() { return Fn; } };
status configure(handle, line_config) { return status::ok; }
status init(Port, mode) { return status::ok; }
template <class F> status start_rx_to_idle(handle, memory::buffer<96>&, F) { return status::ok; }
status transmit(handle, const uint8_t*, unsigned, unsigned)
{
    return busy ? status::busy : status::ok;
}
status abort_tx(handle)
{
    ++aborts;
    busy = false;
    return status::ok;
}
status rx = status::ok;
status rx_status(handle) { return rx; }
status restart_rx(handle) { return rx = status::ok; }
}
#include "../../app/src/vision.cpp"

int main()
{
    using namespace vision;
    using namespace ps2_remote;
    chassis::mode mode{};
    chassis::target target{};
    auto step = [&](uint32_t now, bool automatic)
    {
        tick = now;
        update(automatic, mode, target);
    };
    step(0, false);
    manual_claw(button_square, 0, 1);
    assert(!state.ready);
    manual_claw(button_triangle, button_triangle, 2);
    manual_claw(0, button_triangle, 20);
    manual_claw(0, 0, 30);
    assert(claw_pulse_us == open_us - claw_step_us);
    for (auto key : {button_up, button_down, button_left, button_right})
    {
        manual_claw(key, key, 400);
        assert(claw_pulse_us == open_us - claw_step_us);
    }
    step(410, true);
    assert(state.ready && state.tx.event.value == 1);
    step(420, false);
    step(430, true);
    assert(state.ready);
    bsp::usart::rx = status::error;
    step(431, true);
    assert(state.paused && !state.fault && state.ready && bsp::usart::rx == status::ok);
    step(432, true);
    step(532, true);
    assert(!state.paused && state.tx.mode.active && state.tx.event.value == 1);
    busy = true;
    step(582, true);
    step(593, true);
    assert(aborts == 1 && !state.fault);
    step(594, true);
    uint8_t junk[]{0};
    for (unsigned i = 0; i < 9; ++i)
    {
        receive(uart.instance, junk, 1);
    }
    step(600, true);
    assert(state.paused && !state.live && !state.fault);
    step(610, false);
    manual_claw(button_cross, button_cross, 611);
    manual_claw(0, button_cross, 627);
    assert(!state.ready && claw_pulse_us == open_us);
    step(628, true);
    assert(state.ready && state.tx.event.value == 1);
    step(630, false);
    pwm_ok = false;
    manual_claw(button_triangle, button_triangle, 640);
    manual_claw(0, button_triangle, 660);
    manual_claw(0, 0, 670);
    manual_claw(button_square, 0, 1100);
    assert(!state.ready && claw_errors == 1);
    std::puts("claw, mode switch and UART recovery OK");
}
