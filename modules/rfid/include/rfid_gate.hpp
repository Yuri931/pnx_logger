#pragma once

#include "remoter.hpp"
#include "rfid.hpp"

namespace rfid
{
struct gate
{
    bool recognized = false;
    bool inside = false;

    // 返回提示音次数。失联只重置提示，不作为离开自动区的依据。
    uint8_t accept(const data& block) noexcept
    {
        const auto value = block[0];
        if (value > 1)
        {
            return 0;
        }
        for (const auto byte : block)
        {
            if (byte != value)
            {
                return 0;
            }
        }
        const bool entry = value == 1;
        if (inside == entry && recognized)
        {
            return 0;
        }
        recognized = true;
        if (inside != entry)
        {
            inside = entry;
            remotes::set_enabled(!inside);
        }
        // 调试接管后即使读卡器短暂掉线，也不能让同一张入口卡重新启动底盘。
        if (inside && remotes::enabled())
        {
            return 0;
        }
        return inside ? 1 : 2;
    }
};
} // namespace rfid
