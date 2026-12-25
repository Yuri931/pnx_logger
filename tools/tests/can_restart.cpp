// 用可控的 HAL 返回值验证实际 bxCAN 回调与重启顺序，不模拟电气层。
#include <cassert>
#include <cstdio>
#include "status.hpp"
using pnxtypes::status;
using CHAR = char;
struct TX_SEMAPHORE {};
enum { TX_SUCCESS, HAL_OK = 0, ENABLE, DISABLE = 0, HAL_CAN_STATE_READY = 1,
       HAL_CAN_STATE_ERROR, HAL_CAN_STATE_LISTENING, CAN_IT_RX_FIFO0_MSG_PENDING = 1,
       CAN_IT_RX_FIFO0_OVERRUN = 2, CAN_IT_ERROR_WARNING = 4, CAN_IT_ERROR_PASSIVE = 8,
       CAN_IT_BUSOFF = 16, CAN_IT_LAST_ERROR_CODE = 32, CAN_IT_ERROR = 64,
       CAN_TX_MAILBOX0 = 1, CAN_TX_MAILBOX1 = 2, CAN_TX_MAILBOX2 = 4,
       CAN_RX_FIFO0 = 0, CAN_ID_EXT, CAN_ID_STD, CAN_RTR_DATA, CAN_RTR_REMOTE,
       HAL_CAN_ERROR_BOF = 4, CAN_FILTERMODE_IDMASK, CAN_FILTERSCALE_32BIT,
       CAN_RX_FIFO1, CAN_FLAG_FOV0, CAN_FLAG_ERRI };
int tx_semaphore_put(TX_SEMAPHORE*) { return 0; }
int tx_semaphore_create(TX_SEMAPHORE*, CHAR*, int) { return 0; }
struct CAN_HandleTypeDef
{
    int* Instance;
    unsigned State = HAL_CAN_STATE_READY, ErrorCode = 0, enabled = 0, fifo = 0;
    bool pending = false, stuck = false, fail_start = false, fail_read = false;
};
int bank;
int* const CAN1 = &bank;
CAN_HandleTypeDef hcan1{CAN1}, hcan2{nullptr};
struct CAN_FilterTypeDef
{
    unsigned FilterBank, SlaveStartFilterBank, FilterMode, FilterScale, FilterIdLow;
    unsigned FilterMaskIdLow, FilterFIFOAssignment, FilterActivation;
};
struct CAN_RxHeaderTypeDef { unsigned IDE, ExtId, StdId, RTR, DLC, TransmitGlobalTime; };
using CAN_TxHeaderTypeDef = CAN_RxHeaderTypeDef;
status to_status(int v) { return v ? status::error : status::ok; }
using Handle = CAN_HandleTypeDef*;
void __HAL_CAN_DISABLE_IT(Handle h, unsigned mask) { h->enabled &= ~mask; }
void __HAL_CAN_CLEAR_FLAG(Handle, unsigned) {}
int HAL_CAN_ActivateNotification(Handle h, unsigned m) { h->enabled |= m; return HAL_OK; }
int HAL_CAN_DeactivateNotification(Handle h, unsigned m) { h->enabled &= ~m; return HAL_OK; }
int HAL_CAN_Init(Handle h) { h->State = HAL_CAN_STATE_READY; return HAL_OK; }
int HAL_CAN_Stop(Handle h) { return HAL_CAN_Init(h); }
int HAL_CAN_Start(Handle h)
{
    assert(!h->pending && !h->fifo && !h->enabled && h->State == HAL_CAN_STATE_READY);
    if (h->fail_start)
    {
        h->State = HAL_CAN_STATE_ERROR;
        return 1;
    }
    h->ErrorCode = 0;
    h->State = HAL_CAN_STATE_LISTENING;
    return HAL_OK;
}
int HAL_CAN_AbortTxRequest(Handle h, unsigned m)
{
    assert(m == 7);
    h->pending = h->stuck;
    return HAL_OK;
}
bool HAL_CAN_IsTxMessagePending(Handle h, unsigned) { return h->pending; }
unsigned HAL_CAN_GetRxFifoFillLevel(Handle h, int) { return h->fifo; }
int HAL_CAN_GetRxMessage(Handle h, int, CAN_RxHeaderTypeDef* header, uint8_t*)
{
    if (h->fail_read || !h->fifo)
    {
        return 1;
    }
    --h->fifo;
    *header = {CAN_ID_STD, 0, 0x201, CAN_RTR_DATA, 8, 0};
    return HAL_OK;
}
unsigned HAL_CAN_GetState(Handle h) { return h->State; }
int HAL_CAN_ConfigFilter(Handle, CAN_FilterTypeDef*) { return HAL_OK; }
int HAL_CAN_GetTxMailboxesFreeLevel(Handle) { return 3; }
int HAL_CAN_AddTxMessage(Handle h, CAN_TxHeaderTypeDef*, uint8_t*, uint32_t*)
{
    h->pending = true;
    return HAL_OK;
}
#include "../../bsp/can/src/bxcan.cpp"

static unsigned callbacks;
void feedback(bsp::can::handle, const bsp::can::rx_frame&) { ++callbacks; }
int main()
{
    using namespace bsp::can;
    constexpr auto bus = handle::can1;
    assert(register_rx_callback(bus, rx_callback::bind<feedback>()) == status::ok);
    assert(init(config{bus}) == status::ok);
    auto& h = hcan1;
    h.ErrorCode = 1;
    HAL_CAN_ErrorCallback(&h);
    assert(current_status(bus) == status::ok && h.enabled);
    h.fifo = 3;
    h.pending = true;
    h.ErrorCode = HAL_CAN_ERROR_BOF;
    HAL_CAN_ErrorCallback(&h);
    assert(current_status(bus) == status::error && !h.enabled && !h.pending);
    assert(transmit(bus, 0x200, nullptr, 0) == status::error);
    h.stuck = true;
    assert(restart(bus) != status::ok && !h.enabled);
    h.stuck = false;
    h.fail_start = true;
    assert(restart(bus) != status::ok && !h.enabled && !h.fifo);
    h.fail_start = false;
    assert(restart(bus) == status::ok && h.enabled && !callbacks);
    h.fifo = 1;
    HAL_CAN_RxFifo0MsgPendingCallback(&h);
    assert(callbacks == 1);
    h.fifo = 1;
    h.fail_read = true;
    HAL_CAN_RxFifo0MsgPendingCallback(&h);
    assert(!h.enabled && current_status(bus) == status::error);
    h.fail_read = false;
    assert(restart(bus) == status::ok && !h.fifo && callbacks == 1);
    std::puts("CAN restart OK");
}
