#pragma once

#include <atomic>

namespace imu
{
// 仅供底盘控制线程向 BMI088 线程报告独立的运动证据，不传递轮速或控制指令。
enum class motion
{
    standalone, // 没有外部运动信息的应用沿用 IMU 自身判断
    unknown,
    moving,
    stationary
};

inline std::atomic<motion> wheel_motion{motion::standalone};
} // namespace imu
