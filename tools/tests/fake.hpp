#pragma once
#include <cstdint>
#include <atomic>
#include <cassert>
#include "status.hpp"
namespace tuning
{
inline constexpr float wheel_radius = 0.038f, half_length = 0.099f, half_width = 0.136f;
inline constexpr float direction[4]{1, -1, 1, -1};
}
namespace user_config::remoter
{
inline constexpr uint32_t offline_timeout_ms = 100;
}
inline uint32_t tick=0, irq=36;
inline uint32_t HAL_GetTick() {return tick;}
inline uint32_t __get_IPSR(){return irq;}
inline uint32_t __get_PRIMASK(){return 0;}
inline void __disable_irq(){}
inline void __set_PRIMASK(uint32_t){}
inline void __DMB(){std::atomic_signal_fence(std::memory_order_seq_cst);}
struct Timer {uint32_t CYCCNT=0, CCR3=1700;};
inline Timer timer;
#define TIM1 (&timer)
#define DWT (&timer)
struct CAN_HandleTypeDef {uint32_t ErrorCode=0,ESR=0,RF0R=0,IER=2,TSR=0,MSR=0;};
inline CAN_HandleTypeDef hcan1;
#define CAN1 (&hcan1)
enum {CAN1_RX0_IRQn=20,CAN1_SCE_IRQn=22,CAN_ESR_BOFF=4,CAN_RF0R_FMP0=3,CAN_RF0R_FOVR0=16,CAN_MSR_ERRI=4};
namespace bsp::can {inline struct Model1 {uint32_t popped=0,skipped=0,reason=0;} rx_trace;}
namespace stair {inline struct Model2 {uint8_t mode=0;} debug;}
namespace vision {
inline struct Model3 {
 bool automatic=false,live=false,fault=false,stopped=false,timed_out=false,paused=false;
 uint32_t speed_ms=0,timeouts=0,invalid=0;
 struct {struct {bool active=false;} mode;} tx;
} state;
inline struct Model4 {uint32_t errors=0;} parser;
inline uint32_t rx_errors=0;
inline constexpr uint32_t can_timeout_ms=30;
}
