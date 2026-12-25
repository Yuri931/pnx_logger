#pragma once

#ifdef CAR_LOG
#include <cstdint>
#include "chassis.hpp"
#include "remoter.hpp"

namespace logger
{
// 数值也是 BIN 文件格式的一部分。修改布局时同步更新 tools/log_analysis.py。
enum Boot : uint32_t
{
    start = 1,
    chassis_init,
    can_start,
    can_ready,
    servos,
    stairs,
    camera,
    create_ps2,
    create_control,
    created
};

enum Stage : uint32_t
{
    fetch = 1,
    decide,
    drive,
    sending,
    sleeping
};

enum Trigger : uint32_t
{
    running,
    bus_off,
    no_drain,
    remote_loss,
    manual
};

enum Event : uint16_t
{
    boot = 1,
    pad_state,
    retry,
    remote_state,
    mode_change,
    button_edge,
    wheel_seen,
    wheel_lost,
    wheel_back,
    tx_change,
    current_start,
    vision_state,
    claw_change
};

// 每个槽最后提交 seq，0 表示未写完。时间从同一次上电计算。
struct Stamp
{
    uint32_t seq, ms, cycles;
};

struct Pad
{
    Stamp at;
    float axes[4];
    uint16_t buttons;
    uint8_t raw[9], flags;
};

struct Drive
{
    Stamp at;
    uint32_t input_ms;
    float vx, vy, omega, bench_speed;
    float speed_ref[4]; // 轮侧速度环给定，rad/s
    int16_t rotor_rpm[4], feedback_current[4]; // 来自同一帧 C610 反馈
    int16_t current[4];
    uint16_t age_ms[4], flags, buttons, claw_us;
    uint8_t mode, wheel, arm, tx, valid_mask, vision;
};

struct Change
{
    Stamp at;
    uint16_t kind, detail;
    uint32_t a, b;
};

// 每个线程独占一个环。间隔分别为距上一有效帧、距最近自动切换的毫秒数。
struct Link
{
    Stamp at;
    uint32_t elapsed_ms;
    float axes[4]; // LX、LY、RX、RY。控制侧只使用前三轴。
    uint16_t buttons;
    uint8_t flags, blocked;
};

constexpr unsigned link_capacity = 32;
constexpr unsigned pad_capacity = 240;

struct Wheel
{
    uint32_t frames, last_ms, cycles, max_gap_ms, losses, online;
};

struct Fault
{
    Stamp at;
    uint32_t irq, esr, rf0r, ier, tsr, msr, hal_before, hal_after, remaining;
    uint32_t entered, exited, popped, skipped, reason, polls, published, loops, completed;
    uint32_t wheel_ms[4], wheel_count[4];
    uint32_t finished;
};

struct State
{
    uint32_t magic, version, bytes, hz, boot, error, stage;
    uint32_t polls, good, bad, io_errors, retries, published, last_publish;
    uint32_t loops, completed, last_loop_ms, last_loop_cycles;
    uint32_t rx_in, rx_out, sce_in, sce_out, popped, skipped, reason, stalled;
    uint32_t last_pop_cycles, irq_cycles, max_irq_cycles, max_loop_cycles;
    uint32_t tx_ok, tx_busy, tx_error, trigger, trigger_ms, trigger_cycles, frozen;
    uint32_t input_head, drive_head, event_head[3], ps2_started, control_started;
    uint32_t vision_rx_errors, parser_errors, vision_timeouts, invalid_speeds;
    uint32_t ps2_cycles, last_good, last_complete_cycles, fault_mask;
    Wheel motors[4];
    Fault faults[6]; // 首错、首次 BOFF、积压零出队第 1/8/64/512 次
};

#ifdef CAR_LOG_VISION
struct Camera
{
    Stamp at;
    uint32_t arrival_ms;
    float raw[3], applied[3], measured[3];
    uint8_t protocol_seq, flags;
    uint16_t reserved;
};

static_assert(sizeof(Camera) == 56);
void camera_frame(uint8_t seq, uint32_t arrival, const uint8_t* data, const float* applied,
    const float* measured, uint8_t flags);
constexpr unsigned drive_capacity = 149;
#else
constexpr unsigned drive_capacity = 198;
#endif

struct Recording
{
    State state;
    Pad input[pad_capacity];
    Drive drive[drive_capacity];
    Change events[64]; // 手柄 16 槽、控制 32 槽、CAN 反馈 16 槽
#ifdef CAR_LOG_VISION
    Camera camera[80];
#endif
    Link pad_link[link_capacity];
    Link control_link[link_capacity];
    // 随日志保存当次底盘参数，离线回放不依赖当前 tuning.hpp。
    float radius_m, rotation_arm_m, reduction, direction[4];
};

static_assert(sizeof(Link) == 36);
static_assert(sizeof(Pad) == 40 && sizeof(Drive) == 92 && sizeof(Change) == 24);
static_assert(sizeof(Recording) <= 32768);
extern Recording capture;
extern volatile State& state;
extern volatile uint32_t freeze_request;

void initialize(uint32_t hz);
void mark(Boot step);
void pad(uint32_t now, const uint8_t* raw, const float (&axes)[4], uint16_t buttons, uint8_t flags,
    uint32_t published_ms, uint32_t errors, uint32_t retries, uint32_t good_gap_ms);
void input(uint32_t now, uint32_t stamp, uint16_t buttons, uint16_t pressed, bool valid, bool fresh,
    bool waiting, bool online, const remotes::reading& remote, uint32_t last_auto_ms);
void feedback(unsigned i, uint32_t now, const uint8_t* data);
void sent(const uint8_t* bytes, pnxtypes::status result);
void sample(chassis::mode mode, uint8_t active, const chassis::target& target,
    const volatile float* speed_ref, uint8_t valid_mask);
} // namespace logger
#endif
