#include "control_mode.hpp"
#include "exchange.hpp"
#include "rfid_gate.hpp"
#include <cassert>
#include <cstdio>

int main()
{
    rfid::gate gate{};
    rfid::data entry{}, exit{}, mixed{};
    entry.fill(1);
    mixed[2] = 1;
    control::mode mode{};
    vision::exchange state{};
    auto step = [&](bool select = false, bool stair = false)
    {
        const bool changed = mode.update(remotes::enabled(), select, stair);
        if (state.automatic != mode.automatic)
        {
            state.enter(mode.automatic, 100);
        }
        return changed;
    };

    assert(remotes::enabled() && !step());
    assert(gate.accept(mixed) == 0 && !step());
    assert(step(true) && mode.automatic);
    assert(step(true) && !mode.automatic);
    assert(step(true, true) && !mode.automatic);

    // 入口卡优先于台阶与手柄。重复读卡不能重置握手和投放状态。
    assert(gate.accept(entry) == 1 && !remotes::enabled());
    assert(step(true, true) && mode.automatic && mode.locked);
    assert(state.tx.mode.active && state.tx.mode.value == 1 && state.ready);
    state.tx.mode.active = false;
    state.live = true;
    state.target.vx = 0.4f;
    state.ready = false;
    assert(gate.accept(entry) == 0 && !step() && state.driving() && !state.ready);
    assert(gate.accept(mixed) == 0 && !step() && mode.locked);
    assert(!step(true) && mode.automatic);

#ifdef CAR_LOG
    control::exit_button button{};
    assert(!button.update(true, true, false, false));
    assert(!button.update(false, true, false, true));  // 入区时已按住
    assert(!button.update(false, true, false, false));
    assert(!button.update(false, false, false, true)); // 坏帧
    assert(!button.update(false, true, true, true));   // 重连时已按住
    assert(!button.update(false, true, false, false));
    assert(button.update(false, true, false, true));
    remotes::set_enabled(true);
    assert(step() && !mode.automatic && !mode.locked);
    assert(!state.driving() && state.target.vx == 0 && state.tx.mode.value == 0);
    assert(!button.update(false, true, false, true));
    assert(gate.accept(entry) == 0 && !step());
    gate.recognized = false;
    assert(gate.accept(entry) == 0 && remotes::enabled() && !step());
    assert(gate.accept(exit) == 2 && !step());
    assert(gate.accept(entry) == 1 && step() && mode.automatic);
#else
    gate.recognized = false;
    assert(!step(true) && mode.automatic && !remotes::enabled());
#endif
    assert(gate.accept(exit) == 2 && remotes::enabled());
    assert(step(true) && !mode.automatic && !state.live && state.target.vx == 0);
    assert(!step() && gate.accept(exit) == 0);
    assert(step(true) && mode.automatic);
    assert(gate.accept(entry) == 1 && step() && mode.automatic && mode.locked);
    assert(gate.accept(exit) == 2 && step() && !mode.automatic);
    std::puts("RFID, SELECT and mode handoff OK");
}
