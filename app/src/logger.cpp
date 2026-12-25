#include "logger.hpp"

#ifdef CAR_LOG
#include "bsp_can.hpp"
#include "can.h"
#include "stair.hpp"
#include "tuning.hpp"
#include "user_config.hpp"
#include "vision.hpp"
#include <cstring>

extern volatile bool whole_arm;
extern volatile uint8_t arm_index;
extern "C" void __real_HAL_CAN_IRQHandler(CAN_HandleTypeDef*);

namespace logger
{
Recording capture{};
volatile State& state = capture.state;
volatile uint32_t freeze_request = 0;

namespace
{
Drive row{};
volatile int16_t rotor_rpm[4]{};
volatile int16_t feedback_current[4]{};
uint32_t last_sample = 0;
uint32_t last_loop = 0;
uint32_t sequence[3]{};
uint32_t pad_seq = 0;
uint32_t drive_seq = 0;
uint32_t last_mode = UINT32_MAX;
uint8_t last_pad = 0;
uint8_t last_vision = 0;
uint16_t last_claw = 0;
uint8_t last_tx = 255;
bool nonzero = false;

// 独立于高频历史的冻结开关。只按状态和阻塞项变化记录，正常操纵不占槽。
uint32_t pad_changes = 0;
uint32_t control_changes = 0;
constexpr uint8_t pad_waiting = 8;
constexpr uint8_t pad_permitted = 16;
constexpr uint8_t pad_timeout = 32;
constexpr uint8_t pad_seen = 64;
constexpr uint8_t pad_gap = 128;
constexpr uint8_t held_button = 16;
constexpr uint8_t delay_active = 32;

void record_link(Link* ring, uint32_t& count, uint32_t now, uint32_t elapsed, uint8_t flags,
    uint8_t blocked, uint16_t buttons, const float (&axes)[4])
{
    if (count)
    {
        const auto& prev = ring[(count - 1) % link_capacity];
        // 位 7 只标记此次查询跨过超时，不属于持续状态。
        if ((prev.flags & ~pad_gap) == flags && prev.blocked == blocked &&
            (!(blocked & held_button) || prev.buttons == buttons))
        {
            return;
        }
    }
    auto& slot = ring[count % link_capacity];
    slot.at.seq = 0;
    __DMB();
    slot.at.ms = now;
    slot.at.cycles = DWT->CYCCNT;
    slot.elapsed_ms = elapsed;
    std::memcpy(slot.axes, axes, sizeof(slot.axes));
    slot.buttons = buttons;
    slot.flags = flags;
    slot.blocked = blocked;
    __DMB();
    slot.at.seq = ++count;
}

uint8_t neutral_blockers(const float (&axes)[4], uint16_t buttons)
{
    return (axes[0] != 0) | ((axes[1] != 0) << 1) | ((axes[2] != 0) << 2) |
           ((axes[3] != 0) << 3) | ((buttons != 0) << 4);
}

// 只提交完整槽。每个来源单独写，序号在本来源内单调递增。
void change(unsigned source, Event kind, uint16_t detail, uint32_t a = 0, uint32_t b = 0)
{
    if (state.frozen)
    {
        return;
    }
    constexpr unsigned offsets[] = {0, 16, 48};
    constexpr unsigned sizes[] = {16, 32, 16};
    const auto head = state.event_head[source];
    auto& item = capture.events[offsets[source] + head];
    item.at.seq = 0;
    __DMB();
    item.at.ms = HAL_GetTick();
    item.at.cycles = DWT->CYCCNT;
    item.kind = kind;
    item.detail = detail;
    item.a = a;
    item.b = b;
    __DMB();
    item.at.seq = ++sequence[source];
    state.event_head[source] = (head + 1) % sizes[source];
}

// CAN 严重错误优先于普通遥控超时。IRQ 只置位，不等待线程。
void trigger(Trigger why)
{
    const auto mask = __get_PRIMASK();
    __disable_irq();
    if (!state.frozen &&
        (state.trigger == running || (state.trigger == remote_loss && why != remote_loss)))
    {
        state.trigger_ms = HAL_GetTick();
        state.trigger_cycles = DWT->CYCCNT;
        state.trigger = why;
        state.frozen = why != remote_loss;
    }
    __set_PRIMASK(mask);
}

bool stopped(uint32_t now)
{
    if (freeze_request)
    {
        trigger(manual);
    }
    if (state.trigger == remote_loss && static_cast<int32_t>(now - state.trigger_ms) >= 500)
    {
        state.frozen = 1;
    }
    return state.frozen != 0;
}
} // namespace

void mark(Boot step)
{
    state.boot = step;
    change(1, boot, step);
}

void initialize(uint32_t hz)
{
#ifdef CAR_LOG_VISION
    state.version = 6;
#else
    state.version = 5;
#endif
    capture.radius_m = tuning::wheel_radius;
    capture.rotation_arm_m = tuning::half_length + tuning::half_width;
    capture.reduction = 36.0f; // M2006 P36，与 m2006.hpp 一致
    std::memcpy(capture.direction, tuning::direction, sizeof(capture.direction));
    state.bytes = sizeof(Recording);
    state.hz = hz;
    state.magic = 0x31474F4C; // LOG1
    row.tx = 255;
    mark(start);
}

void pad(uint32_t now, const uint8_t* raw, const float (&axes)[4], uint16_t buttons, uint8_t flags,
    uint32_t published_ms, uint32_t errors, uint32_t retries, uint32_t good_gap_ms)
{
    state.ps2_cycles = DWT->CYCCNT;
    state.io_errors = errors;
    const bool valid = flags & 2;
    const bool late = good_gap_ms > user_config::remoter::offline_timeout_ms;
    // 短暂坏帧留在高频日志。查询本身中断时，首个好帧也能揭示超时间隔。
    const auto previous =
        pad_changes ? capture.pad_link[(pad_changes - 1) % link_capacity].flags : 0;
    const bool gate_changed = (previous ^ flags) & (pad_waiting | pad_permitted);
    if (valid || late || !pad_changes || gate_changed)
    {
        uint8_t status = flags & 0x1E; // 保留有效、发布、回中和权限，忽略单次 SPI 波动。
        if (valid || state.good)
        {
            status |= pad_seen;
        }
        if (late && !valid)
        {
            status |= pad_timeout;
        }
        if (late && valid && state.good && !(previous & pad_timeout))
        {
            status |= pad_gap;
        }
        uint8_t blocked = 0;
        if (valid && (flags & pad_waiting) && (flags & pad_permitted))
        {
            blocked = neutral_blockers(axes, buttons);
        }
        record_link(capture.pad_link, pad_changes, now, good_gap_ms, status, blocked, buttons, axes);
    }
    if (valid)
    {
        ++state.good;
        state.last_good = now;
    }
    else if (flags & 1)
    {
        ++state.bad;
    }
    if (flags & 4)
    {
        ++state.published;
        state.last_publish = published_ms;
    }
    if (retries != state.retries)
    {
        state.retries = retries;
        change(0, retry, 0, retries);
    }
    if (stopped(now))
    {
        return;
    }
    auto& slot = capture.input[state.input_head];
    slot.at.seq = 0;
    __DMB();
    slot.at.ms = now;
    slot.at.cycles = state.ps2_cycles;
    std::memcpy(slot.axes, axes, sizeof(slot.axes));
    slot.buttons = buttons;
    std::memcpy(slot.raw, raw, sizeof(slot.raw));
    slot.flags = flags;
    __DMB();
    slot.at.seq = ++pad_seq;
    state.input_head = (state.input_head + 1) % pad_capacity;
    if (last_pad != flags)
    {
        change(0, pad_state, flags, state.polls, state.published);
        last_pad = flags;
    }
}

void input(uint32_t now, uint32_t stamp, uint16_t buttons, uint16_t pressed, bool valid, bool fresh,
    bool waiting, bool online, const remotes::reading& remote, uint32_t last_auto_ms)
{
    state.stage = decide;
    const auto cycles = DWT->CYCCNT;
    if (last_loop && cycles - last_loop > state.max_loop_cycles)
    {
        state.max_loop_cycles = cycles - last_loop;
    }
    last_loop = cycles;
    state.last_loop_cycles = cycles;
    state.last_loop_ms = now;
    const uint16_t flags = valid | (fresh << 1) | (waiting << 2) | (online << 3);
    const bool changed = (row.flags & 15) != flags;
    if (changed || !control_changes || (waiting && fresh))
    {
        // 按原控制映射还原三轴。计时从模式切换起算，不要求持续回中 120 ms。
        const uint32_t elapsed = now - last_auto_ms;
        const float axes[]{-remote.right_y, remote.right_x, -remote.left_x, 0.0f};
        uint8_t blocked = 0;
        if (waiting && fresh)
        {
            blocked = neutral_blockers(axes, remote.buttons);
            if (elapsed <= 120)
            {
                blocked |= delay_active;
            }
        }
        record_link(capture.control_link, control_changes, now, elapsed, flags, blocked,
            remote.buttons, axes);
    }
    if (changed)
    {
        change(1, remote_state, flags, stamp, now);
        if ((row.flags & 8) && !fresh && !(row.vision & 1) && row.mode != 0)
        {
            trigger(remote_loss);
        }
    }
    if (pressed)
    {
        change(1, button_edge, pressed, buttons, stamp);
    }
    row.flags = flags;
    row.input_ms = stamp;
    row.buttons = buttons;
    row.tx = 255;
    stopped(now);
}

// CAN RX0 单写，主循环只在很短的临界区内检查过期或读取最新到达时间。
void feedback(unsigned i, uint32_t now, const uint8_t* data)
{
    // 驱动已校验标准帧、ID 和长度。只取原始有符号数，换算放到电脑端。
    rotor_rpm[i] = static_cast<int16_t>((data[2] << 8) | data[3]);
    feedback_current[i] = static_cast<int16_t>((data[4] << 8) | data[5]);
    auto& m = state.motors[i];
    const uint32_t gap = now - m.last_ms;
    if (m.frames == 0)
    {
        change(2, wheel_seen, i);
    }
    else
    {
        if (gap > m.max_gap_ms)
        {
            m.max_gap_ms = gap;
        }
        if (!m.online || gap > vision::can_timeout_ms)
        {
            if (m.online)
            {
                ++m.losses;
                change(2, wheel_lost, i, m.last_ms, gap);
            }
            change(2, wheel_back, i, gap, m.losses);
        }
    }
    ++m.frames;
    m.last_ms = now;
    m.cycles = DWT->CYCCNT;
    m.online = 1;
}

void sent(const uint8_t* bytes, pnxtypes::status result)
{
    using pnxtypes::status;
    if (result == status::ok)
    {
        ++state.tx_ok;
    }
    else if (result == status::busy)
    {
        ++state.tx_busy;
    }
    else
    {
        ++state.tx_error;
    }
    row.tx = static_cast<uint8_t>(result);
    if (row.tx != last_tx)
    {
        change(1, tx_change, row.tx, state.tx_busy, state.tx_error);
        last_tx = row.tx;
    }
    bool moving = false;
    for (unsigned i = 0; i < 4; ++i)
    {
        row.current[i] = static_cast<int16_t>((bytes[2 * i] << 8) | bytes[2 * i + 1]);
        moving |= row.current[i] != 0;
    }
    if (moving && !nonzero)
    {
        uint32_t pair[2];
        std::memcpy(pair, row.current, sizeof(pair));
        change(1, current_start, row.tx, pair[0], pair[1]);
    }
    nonzero = moving;
}

void sample(chassis::mode mode, uint8_t active, const chassis::target& target,
    const volatile float* speed_ref, uint8_t valid_mask)
{
    const uint32_t now = HAL_GetTick();
    if (stopped(now))
    {
        return;
    }
    const auto& v = vision::state;
    row.vision = v.automatic | (v.live << 1) | (v.tx.mode.active << 2) | (v.fault << 3) |
                 (v.stopped << 4) | (v.timed_out << 5) | (v.paused << 6);
    if (row.vision != last_vision)
    {
        last_vision = row.vision;
        change(1, vision_state, row.vision, v.speed_ms, v.timeouts);
    }
    row.claw_us = static_cast<uint16_t>(TIM1->CCR3);
    if (row.claw_us != last_claw)
    {
        change(1, claw_change, row.claw_us);
        last_claw = row.claw_us;
    }
    row.mode = static_cast<uint8_t>(mode);
    row.wheel = active;
    row.arm = arm_index;
    row.flags = (row.flags & 15) | (whole_arm << 4) | (stair::debug.mode << 5);
    const uint32_t modes = row.mode | (active << 4) | (row.arm << 8) | ((row.flags & 0xF0) << 12) |
                           ((row.vision & 1) << 20);
    if (modes != last_mode)
    {
        change(1, mode_change, row.mode, modes, row.buttons);
        last_mode = modes;
    }
    const bool due = !drive_seq || now - last_sample >= 20;
    for (unsigned i = 0; i < 4; ++i)
    {
        auto& m = state.motors[i];
        const auto mask = __get_PRIMASK();
        __disable_irq();
        const bool seen = m.frames != 0;
        const auto stamp = m.last_ms;
        const auto age = HAL_GetTick() - stamp;
        const bool lost = m.online && age > vision::can_timeout_ms;
        if (due)
        {
            row.rotor_rpm[i] = rotor_rpm[i];
            row.feedback_current[i] = feedback_current[i];
        }
        if (lost)
        {
            m.online = 0;
            ++m.losses;
        }
        __set_PRIMASK(mask);
        if (lost)
        {
            change(1, wheel_lost, i, stamp, age);
        }
        if (due)
        {
            row.age_ms[i] = !seen ? 65535 : (age > 65534 ? 65534 : age);
            row.speed_ref[i] = speed_ref[i];
        }
    }
    if (!due || state.frozen)
    {
        return;
    }
    last_sample = now;
    state.vision_rx_errors = vision::rx_errors;
    state.parser_errors = vision::parser.errors;
    state.vision_timeouts = v.timeouts;
    state.invalid_speeds = v.invalid;
    row.at.ms = now;
    row.at.cycles = DWT->CYCCNT;
    row.vx = target.vx;
    row.vy = target.vy;
    row.omega = target.omega;
    row.bench_speed = target.velocity;
    row.valid_mask = valid_mask;
    for (unsigned i = 0; i < 4; ++i)
    {
        if (row.age_ms[i] > vision::can_timeout_ms)
        {
            row.valid_mask &= ~(1U << i);
        }
    }
    auto& slot = capture.drive[state.drive_head];
    slot.at.seq = 0;
    __DMB();
    slot = row;
    __DMB();
    slot.at.seq = ++drive_seq;
    state.drive_head = (state.drive_head + 1) % drive_capacity;
}

#ifdef CAR_LOG_VISION
void camera_frame(uint8_t seq, uint32_t arrival, const uint8_t* data, const float* applied,
    const float* measured, uint8_t flags)
{
    static uint32_t count = 0;
    if (state.frozen)
    {
        return;
    }
    auto& slot = capture.camera[count % 80];
    slot.at.seq = 0;
    __DMB();
    slot.at.ms = HAL_GetTick();
    slot.at.cycles = DWT->CYCCNT;
    slot.arrival_ms = arrival;
    slot.protocol_seq = seq;
    slot.flags = flags;
    std::memcpy(slot.raw, data, sizeof(slot.raw));
    std::memcpy(slot.applied, applied, sizeof(slot.applied));
    std::memcpy(slot.measured, measured, sizeof(slot.measured));
    __DMB();
    slot.at.seq = ++count;
}
#endif

// CAN1 RX0 与 SCE 的抢占优先级相同，两者不会相互嵌套。
// 保存入口寄存器，尤其是 HAL 会清掉的 LEC 和 FIFO 溢出位。
extern "C" void __wrap_HAL_CAN_IRQHandler(CAN_HandleTypeDef* hcan)
{
    const uint32_t irq = __get_IPSR();
    const bool rx = irq == CAN1_RX0_IRQn + 16U;
    if (hcan != &hcan1 || (!rx && irq != CAN1_SCE_IRQn + 16U))
    {
        __real_HAL_CAN_IRQHandler(hcan);
        return;
    }
    const auto cycles = DWT->CYCCNT;
    const uint32_t entered = rx ? ++state.rx_in : ++state.sce_in;
    const auto esr = CAN1->ESR;
    const auto rf = CAN1->RF0R;
    const auto ier = CAN1->IER;
    const auto tsr = CAN1->TSR;
    const auto msr = CAN1->MSR;
    const auto before = hcan->ErrorCode;
    const auto popped = bsp::can::rx_trace.popped;
    const auto skipped = bsp::can::rx_trace.skipped;
    const auto now = HAL_GetTick();

    auto save = [&](unsigned index)
    {
        auto& f = state.faults[index];
        if (f.at.seq)
        {
            return;
        }
        f.at.ms = now;
        f.at.cycles = cycles;
        f.irq = irq;
        f.esr = esr;
        f.rf0r = rf;
        f.ier = ier;
        f.tsr = tsr;
        f.msr = msr;
        f.hal_before = before;
        f.entered = entered;
        f.polls = state.polls;
        f.published = state.published;
        f.loops = state.loops;
        f.completed = state.completed;
        for (unsigned i = 0; i < 4; ++i)
        {
            f.wheel_ms[i] = state.motors[i].last_ms;
            f.wheel_count[i] = state.motors[i].frames;
        }
        __DMB();
        f.at.seq = state.rx_in + state.sce_in;
        state.fault_mask |= 1U << index;
    };
    const auto saved = state.fault_mask;
    if (!(saved & 1U) && ((esr & 0x77U) || (rf & CAN_RF0R_FOVR0) || (msr & CAN_MSR_ERRI)))
    {
        save(0);
    }
    if (!(saved & 2U) && (esr & CAN_ESR_BOFF))
    {
        save(1);
        trigger(bus_off);
    }

    __real_HAL_CAN_IRQHandler(hcan);

    const auto remaining = CAN1->RF0R;
    const auto exited = rx ? ++state.rx_out : ++state.sce_out;
    state.popped = bsp::can::rx_trace.popped;
    state.skipped = bsp::can::rx_trace.skipped;
    state.reason = state.skipped == skipped ? 0U : bsp::can::rx_trace.reason;
    if (state.popped != popped)
    {
        state.last_pop_cycles = DWT->CYCCNT;
    }
    if (rx)
    {
        if ((rf & CAN_RF0R_FMP0) && (remaining & CAN_RF0R_FMP0) && popped == state.popped)
        {
            const auto n = ++state.stalled;
            if (n == 1)
            {
                save(2);
            }
            if (n == 8)
            {
                save(3);
            }
            if (n == 64)
            {
                save(4);
                trigger(no_drain);
            }
            if (n == 512)
            {
                save(5);
            }
        }
        else
        {
            state.stalled = 0;
        }
    }
    const uint32_t added = state.fault_mask ^ saved;
    if (added)
    {
        for (unsigned i = 0; i < 6; ++i)
        {
            if ((added & (1U << i)) == 0)
            {
                continue;
            }
            auto& f = state.faults[i];
            f.hal_after = hcan->ErrorCode;
            f.remaining = remaining;
            f.exited = exited;
            f.popped = state.popped;
            f.skipped = state.skipped;
            f.reason = state.reason;
            __DMB();
            f.finished = 1;
        }
    }
    state.irq_cycles = DWT->CYCCNT - cycles;
    if (state.irq_cycles > state.max_irq_cycles)
    {
        state.max_irq_cycles = state.irq_cycles;
    }
}
} // namespace logger
#endif
