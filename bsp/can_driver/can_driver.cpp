/**
 * @file can_driver.cpp
 * @author Jiang Ling (Jianglnggoo@gmail.com)
 * @brief STM32 bxCAN 板级驱动实现
 * @version 0.1
 * @date 2026-12-14
 * 
 * @copyright Copyright (c) 2026
 */

#include "can_driver.hpp"

#include "isr_lock.hpp"

namespace bsp::can
{
// 匿名命名空间将内部状态表与中断转发函数限制在本编译单元内，避免污染全局符号
namespace
{

// =========================================================================
// 1. 内部数据结构与总线回调表
// =========================================================================

// 单条 CAN 总线的协议回调登记表：callbacks 存固定容量槽位，callbackCount 记实际已用数量
struct CanCallbackMap
{
    CAN_HandleTypeDef* hcan{ nullptr };
    RxCallback         callbacks[MAX_CALLBACK_PER_BUS]{ nullptr };
    std::size_t        callbackCount{ 0U };
};

CanCallbackMap g_maps[MAX_BUS_COUNT]{};
std::size_t    g_mapCount{ 0U };

CanCallbackMap* FindMap(const CAN_HandleTypeDef* hcan)
{
    for (std::size_t i = 0U; i < g_mapCount; ++i)
    {
        if (g_maps[i].hcan == hcan)
            return &g_maps[i];
    }
    return nullptr;
}

CanCallbackMap* FindOrCreateMap(CAN_HandleTypeDef* hcan)
{
    CanCallbackMap* map = FindMap(hcan);
    if (map != nullptr)
        return map;

    if (g_mapCount >= MAX_BUS_COUNT)
        return nullptr;

    g_maps[g_mapCount]      = CanCallbackMap{};
    g_maps[g_mapCount].hcan = hcan;
    return &g_maps[g_mapCount++];
}

// =========================================================================
// 2. 硬件中断接收总分发（FIFO0 / FIFO1）
// =========================================================================

void DispatchRx(CAN_HandleTypeDef* hcan, const uint32_t rxFifo)
{
    if (hcan == nullptr)
        return;

    // 硬件 FIFO 深度为 3 帧，必须用 while 一次性读空，防止突发多帧时溢出丢包
    while (HAL_CAN_GetRxFifoFillLevel(hcan, rxFifo) > 0U)
    {
        CAN_RxHeaderTypeDef header{};
        uint8_t             data[MAX_DATA_SIZE]{};

        if (HAL_CAN_GetRxMessage(hcan, rxFifo, &header, data) != HAL_OK)
            break;

        // CAN1/CAN2 共用本分发函数，中断触发时仅传入 hcan，故需按 hcan 查出对应总线的回调表
        const CanCallbackMap* map = FindMap(hcan);
        if (map == nullptr)
            continue;

        // 仅遍历前 callbackCount 个已登记槽位，避免在 ISR 中空扫未用槽位
        for (std::size_t i = 0U; i < map->callbackCount; ++i)
        {
            if (map->callbacks[i] != nullptr)
                map->callbacks[i](hcan, &header, data);
        }
    }
}

// 自定义 HAL 回调适配函数（非官方 __weak 弱函数）：HAL 回调仅传 hcan 单参数，这里补齐 FIFO 编号
void Fifo0ReceiveCallback(CAN_HandleTypeDef* hcan)
{
    DispatchRx(hcan, CAN_RX_FIFO0);
}

void Fifo1ReceiveCallback(CAN_HandleTypeDef* hcan)
{
    DispatchRx(hcan, CAN_RX_FIFO1);
}

} // namespace

// =========================================================================
// 3. 初始化与回调注册实现
// =========================================================================

bool RegisterCallback(CAN_HandleTypeDef* hcan, const RxCallback callback)
{
    if (hcan == nullptr || callback == nullptr)
        return false;

    // 防止注册修改回调表期间被 CAN 接收中断抢占读到半初始化状态
    utils::IsrGuard guard;

    CanCallbackMap* map = FindOrCreateMap(hcan);
    if (map == nullptr)
        return false;

    // 去重：同一协议回调已登记时直接成功返回，避免一帧被重复分发两次
    for (std::size_t i = 0U; i < map->callbackCount; ++i)
    {
        if (map->callbacks[i] == callback)
            return true;
    }

    if (map->callbackCount >= MAX_CALLBACK_PER_BUS)
        return false;

    map->callbacks[map->callbackCount++] = callback;
    return true;
}

bool InitMainCallback(CAN_HandleTypeDef* hcan)
{
    if (hcan == nullptr)
        return false;

    // 将本驱动的“总插排”挂接到 HAL 的 FIFO0/FIFO1 中断入口，替代易冲突的全局 __weak 回调
    const HAL_StatusTypeDef fifo0Ok =
        HAL_CAN_RegisterCallback(hcan, HAL_CAN_RX_FIFO0_MSG_PENDING_CB_ID, Fifo0ReceiveCallback);
    const HAL_StatusTypeDef fifo1Ok =
        HAL_CAN_RegisterCallback(hcan, HAL_CAN_RX_FIFO1_MSG_PENDING_CB_ID, Fifo1ReceiveCallback);

    return (fifo0Ok == HAL_OK) && (fifo1Ok == HAL_OK);
}

bool ConfigFilterAcceptAll(CAN_HandleTypeDef* hcan,
                           const uint32_t     filterBank,
                           const uint32_t     rxFifo)
{
    if (hcan == nullptr)
        return false;

    // 32 位掩码模式下 Mask 全 0 表示所有位均不筛选（全部放行），由上层协议回调按 ID 认领
    CAN_FilterTypeDef filter{};
    filter.FilterIdHigh         = 0x0000U;
    filter.FilterIdLow          = 0x0000U;
    filter.FilterMaskIdHigh     = 0x0000U;
    filter.FilterMaskIdLow      = 0x0000U;
    filter.FilterFIFOAssignment = rxFifo;
    filter.FilterBank           = filterBank;
    filter.FilterMode           = CAN_FILTERMODE_IDMASK;
    filter.FilterScale          = CAN_FILTERSCALE_32BIT;
    filter.FilterActivation     = CAN_FILTER_ENABLE;
    filter.SlaveStartFilterBank = 14U; // F4 共 28 组过滤器：0~13 分配给主 CAN1，14~27 给从 CAN2

    return HAL_CAN_ConfigFilter(hcan, &filter) == HAL_OK;
}

bool Start(CAN_HandleTypeDef* hcan, const uint32_t activeITs)
{
    if (hcan == nullptr)
        return false;

    if (HAL_CAN_Start(hcan) != HAL_OK)
        return false;

    return HAL_CAN_ActivateNotification(hcan, activeITs) == HAL_OK;
}

// =========================================================================
// 4. 数据发送实现
// =========================================================================

bool SendMessage(CAN_HandleTypeDef*         hcan,
                 const CAN_TxHeaderTypeDef* header,
                 const uint8_t              data[])
{
    if (hcan == nullptr || header == nullptr)
        return false;

    if (header->DLC > MAX_DATA_SIZE)
        return false;

    // 允许发送 0 字节空帧时 data 为 nullptr
    if (header->DLC > 0U && data == nullptr)
        return false;

    // 保护查询空邮箱 + 写入邮箱的原子性，防止任务与定时器中断并发争抢同一发送邮箱
    utils::IsrGuard guard;

    // bxCAN 仅有 3 个硬件发送邮箱，满时立即返回 false 交由上层决策，不在底层忙等卡死
    if (HAL_CAN_GetTxMailboxesFreeLevel(hcan) == 0U)
        return false;

    uint32_t txMailbox = 0U;
    return HAL_CAN_AddTxMessage(hcan, header, data, &txMailbox) == HAL_OK;
}

bool SendStandardFrame(CAN_HandleTypeDef* hcan,
                       const uint32_t     stdId,
                       const uint8_t      data[],
                       const uint8_t      length)
{
    if (stdId > MAX_STANDARD_ID || length > MAX_DATA_SIZE)
        return false;

    CAN_TxHeaderTypeDef header{};
    header.StdId              = stdId;
    header.ExtId              = 0U;
    header.IDE                = CAN_ID_STD;
    header.RTR                = CAN_RTR_DATA;
    header.DLC                = length;
    header.TransmitGlobalTime = DISABLE;

    return SendMessage(hcan, &header, data);
}

} // namespace bsp::can
