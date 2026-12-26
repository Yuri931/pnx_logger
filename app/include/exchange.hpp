#pragma once

#include "vision_link.hpp"

namespace vision
{
// 一次 RFID 自动区间最多放一次。速度闭环仍由 chassis::update 执行。
struct exchange
{
    link tx{};
    speed target{};
    bool automatic = false;
    bool fault = false;
    bool paused = false;
    bool stabilizing = false;
    uint32_t stable_since = 0;
    uint32_t pauses = 0;
    static constexpr uint32_t stable_ms = 100;
    bool stopped = false;
    bool ready = false;
    bool opening = false;
    bool done = false;
    bool have_action = false;
    uint8_t last_action = 0;
    uint8_t last_seq = 0;
    uint32_t start_ms = 0;
    uint32_t open_ms = 0;
    uint32_t speed_ms = 0;
    bool live = false;
    bool timed_out = false;
    uint32_t timeouts = 0;
    uint32_t valid_speeds = 0;
    uint32_t rejected = 0;
    uint32_t duplicates = 0;
    uint32_t invalid = 0;

    void enter(bool automatic_now, bool loaded, uint32_t now)
    {
        automatic = automatic_now;
        start_ms = now;
        fault = false;
        paused = false;
        stabilizing = false;
        stopped = false;
        ready = automatic && loaded;
        opening = false;
        done = false;
        live = false;
        timed_out = false;
        have_action = false;
        target = {};
        tx.mode.set(automatic ? 1 : 0);
        tx.event = {};
        if (automatic)
        {
            // tx.event.set(ready ? 1 : 2);
            if (ready) // 加
            {
                tx.event.set(1);
            }
        }
    }

    // 通信中断只撤销运动许可。保留 Stop、动作去重、装载和已投放状态。
    void pause()
    {
        if (!automatic || fault)
        {
            return;
        }
        if (!paused)
        {
            ++pauses;
        }
        // paused = true;
        stabilizing = false;
        // live = false;
        // target = {};
    }

    // 只有有效速度帧能喂狗。收到全零是有效命令，仍然闭环控零速。
    void tick(uint32_t now, bool feedback_ok, uint32_t opening_ms)
    {
        if (!automatic || fault)
        {
            return;
        }

        // 已发出的开爪脉冲不会因通信暂停而撤回，也不能重发。
        if (opening && now - open_ms >= opening_ms)
        {
            opening = false;
            done = true;
            tx.event.set(3);
        }
        if (!feedback_ok)
        {
            pause();
            return;
        }
        if (paused)
        {
            if (!stabilizing)
            {
                stable_since = now;
                stabilizing = true;
            }
            if (now - stable_since < stable_ms)
            {
                return;
            }
            paused = false;
            stabilizing = false;
            start_ms = now;
            // 新序号重新确认自动模式。之前缓存的速度无权恢复输出。
            if (!stopped)
            {
                tx.mode.set(1);
                // 视觉端遇到新的模式序号会清掉事件，待模式 ACK 后重报当前状态。
                // 开爪中等计时结束再报 Done，避免重报 Ready。
                tx.event = {};
                if (!opening)
                {
                    // const uint8_t availability = ready ? 1 : 2;
                    // tx.event.set(done ? 3 : availability);
                    if (done)
                    {
                        tx.event.set(3);
                    }
                    else if (ready)
                    {
                        tx.event.set(1);
                    }
                }
            }
        }
        if (!timed_out && now - (live ? speed_ms : start_ms) > 100)
        {
            ++timeouts;
            timed_out = true;
            // live = false;
            // target = {};
        }
    }

    bool driving() const
    {
        // return automatic && !fault && !paused && live && !tx.mode.active;
        return automatic && live;
    }

    // now 与 stamp 分别是处理和 DMA 到达时刻。open() 只写一次 PWM，绝不等待。
    template <class Open>
    void receive(uint16_t id, uint8_t seq, const uint8_t* data, unsigned n, uint32_t stamp,
        uint32_t now, float vmax, float wmax, Open open)
    {
        if (id == 3 && n == 3)
        {
            tx.confirm(data);
            return;
        }
        if (id == 1 && n == 12)
        {
            speed v{};
            // if (!unpack(data, v) || std::fabs(v.vx) > 5 || std::fabs(v.vy) > 5 ||
            //     std::fabs(v.omega) > 20 || now - stamp > 100)
            if (!unpack(data, v))
            {
                ++invalid;
                return;
            }
            ++valid_speeds;
            // if (!automatic || fault || paused || tx.mode.active)
            if (!automatic || fault)
            {
                return;
            }
            const float norm = std::sqrt(v.vx * v.vx + v.vy * v.vy);
            if (norm > vmax)
            {
                const float scale = vmax / norm;
                v.vx *= scale;
                v.vy *= scale;
            }
            v.omega = std::clamp(v.omega, -wmax, wmax);
            speed_ms = stamp;
            timed_out = false;
            live = true;
            target = stopped ? speed{} : v;
            return;
        }
        if (id != 2 || n != 1 || (data[0] != 1 && data[0] != 2))
        {
            return;
        }
        // ACK 只表示收到了。拒绝过的动作也要去重，避免重发时意外生效。
        tx.acknowledge(seq);
        if (have_action && last_seq == seq && last_action == data[0])
        {
            ++duplicates;
            return;
        }
        have_action = true;
        last_seq = seq;
        last_action = data[0];
        if (!automatic || fault)
        {
            ++rejected;
            return;
        }
        if (data[0] == 2)
        {
            // v0.5 没定义解除停止，本版锁到下次切模式。零速帧不会解锁。
            stopped = true;
            target = {};
            ready = false;
            if (!opening && !done)
            {
                // tx.event.set(2);
            }
            return;
        }
        // if (!driving() || stopped || !ready || tx.event.active || now - stamp > 50 ||
        //     now - speed_ms > 100)
        if (!ready)
        {
            ++rejected;
            // 瞬时拒绝不消耗装载资格。仅允许视觉用新序号重新请求。
            return;
        }
        // ready = false;
        if (!open())
        {
            // 夹爪状态不确定，本轮禁止再开爪，底盘仍独立跟随。
            // tx.event.set(2);
            return;
        }
        ready = false;
        opening = true;
        open_ms = now;
        // 保持跟随。后续继续接收视觉速度，不在松爪瞬间刹车。
    }
};
} // namespace vision
