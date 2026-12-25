#include "exchange.hpp"
#include <cassert>
#include <cstdio>
#include <limits>

int main()
{
    vision::exchange e{};
    unsigned opens = 0;
    bool pwm_ok = true;
    auto open = [&]()
    {
        ++opens;
        return pwm_ok;
    };
    auto speed = [&](uint32_t stamp, uint32_t now, float vx = 0.4f)
    {
        const float data[]{vx, 0, 7};
        e.receive(1, 0, reinterpret_cast<const uint8_t*>(data), 12, stamp, now, 0.7f, 4, open);
    };
    auto action = [&](uint32_t now, uint8_t seq, uint8_t value)
    {
        e.receive(2, seq, &value, 1, now, now, 0.7f, 4, open);
    };
    auto send = [](const uint8_t*, unsigned) { return true; };
    auto confirm = [&](uint8_t seq)
    {
        const uint8_t ack[]{0x11, 0, seq};
        e.receive(3, 0, ack, 3, 0, 0, 0.7f, 4, open);
    };
    e.enter(true, true, 0);
    e.tx.send(0, nullptr, send);
    const auto old = e.tx.mode.seq;
    confirm(old);
    e.tx.send(1, nullptr, send);
    e.tx.event.confirm(e.tx.event.seq);
    speed(2, 2, 2);
    assert(e.driving() && e.target.vx == 0.7f && e.target.omega == 4);
    e.tick(3, false, 350);
    speed(4, 4);
    action(5, 1, 1);
    assert(e.paused && !e.fault && !e.driving() && !e.live && e.target.vx == 0);
    assert(opens == 0 && e.ready && e.rejected == 1);
    e.tx.send(5, nullptr, send);
    e.tick(6, true, 350);
    e.tick(105, true, 350);
    assert(e.paused);
    e.tick(106, false, 350);
    e.tick(107, true, 350);
    e.tick(206, true, 350);
    assert(e.paused && e.pauses == 1);
    e.tick(207, true, 350);
    e.tx.send(207, nullptr, [](const uint8_t*, unsigned) { return false; });
    assert(!e.tx.mode.sent && !e.paused && e.tx.mode.active);
    e.tx.send(208, nullptr, send);
    confirm(old);
    speed(209, 209);
    assert(!e.driving());
    confirm(e.tx.mode.seq);
    assert(!e.driving());
    e.tx.send(210, nullptr, send);
    assert(e.tx.event.sent && e.tx.event.value == 1);
    e.tx.event.confirm(e.tx.event.seq);
    speed(10, 210);
    speed(210, 210, std::numeric_limits<float>::quiet_NaN());
    assert(!e.driving() && e.invalid == 2);
    speed(211, 211);
    assert(e.driving() && e.target.vx == 0.4f);
    action(212, 1, 1);
    assert(opens == 0 && e.duplicates == 1);
    action(213, 2, 1);
    assert(opens == 1 && e.opening);
    e.tick(214, false, 350);
    e.tick(563, false, 350);
    assert(e.done && e.tx.event.value == 3 && !e.ready);
    action(564, 3, 2);
    e.tick(565, true, 350);
    e.tick(665, true, 350);
    e.tx.mode.active = false;
    speed(666, 666);
    assert(e.stopped && e.target.vx == 0 && opens == 1);
    e.enter(true, true, 700);
    e.tx.mode.active = e.tx.event.active = false;
    speed(701, 701);
    pwm_ok = false;
    action(702, 4, 1);
    action(703, 5, 1);
    assert(opens == 2 && !e.ready && !e.opening && e.tx.event.value == 2 && e.driving());
    e.tick(802, true, 350);
    assert(e.timed_out && !e.driving() && e.target.vx == 0);
    speed(803, 803);
    assert(e.driving());
    e.pause();
    e.tick(UINT32_MAX - 50, true, 350);
    e.tick(49, true, 350);
    assert(!e.paused && e.tx.mode.active && !e.driving());
    assert(e.tx.event.active && e.tx.event.value == 2);
    e.enter(false, false, 100);
    speed(101, 101);
    assert(!e.driving());
    std::puts("vision recovery OK");
}
