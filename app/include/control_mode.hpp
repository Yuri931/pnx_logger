#pragma once

namespace control
{
// RFID 权限变化优先于同一周期的手柄按键。无卡时保留 SELECT 双向调试。
struct mode
{
    bool automatic = false;
    bool locked = false;

    bool update(bool permitted, bool select_pressed, bool stair_active) noexcept
    {
        const bool rfid_locked = !permitted;
        if (locked != rfid_locked)
        {
            locked = rfid_locked;
            automatic = locked;
            return true;
        }
        if (locked || !select_pressed)
        {
            return false;
        }
        automatic = !stair_active && !automatic;
        return true;
    }
};

#ifdef CAR_LOG
// 禁控时只有调试固件识别 SELECT。入区、失联重连后，先看到松开才接受按下。
struct exit_button
{
    bool armed = false;

    bool update(bool permitted, bool valid, bool offline, bool down) noexcept
    {
        if (permitted || offline)
        {
            armed = false;
        }
        if (permitted || !valid)
        {
            return false;
        }
        const bool pressed = armed && down;
        armed = !down;
        return pressed;
    }
};
#endif
} // namespace control
