/**
 * @file can_driver.hpp
 * @author Jiang Ling (Jianglnggoo@gmail.com)
 * @brief STM32 bxCAN 板级驱动封装（多协议回调分发 + 临界区安全发送）
 * @version 0.1
 * @date 2026-12-13
 * 
 * @copyright Copyright (c) 2026
 * 
 */

#pragma once

#include "main.h"

#include <cstddef>
#include <cstdint>

namespace bsp::can
{

// =========================================================================
// 1. 常量与回调类型定义
// =========================================================================

inline constexpr std::size_t MAX_BUS_COUNT        = 2U;     ///< 芯片最大 bxCAN 总线数（CAN1/CAN2）
inline constexpr std::size_t MAX_CALLBACK_PER_BUS = 8U;     ///< 单条总线最多挂载的协议回调数
inline constexpr uint8_t     MAX_DATA_SIZE        = 8U;     ///< 经典 CAN 单帧最大载荷字节数
inline constexpr uint32_t    MAX_STANDARD_ID      = 0x7FFU; ///< 11 位标准帧最大 ID

/**
 * @brief   协议层 CAN 接收回调函数签名
 * @param   hcan    收到报文的 CAN 外设句柄（如 &hcan1 / &hcan2）
 * @param   header  接收帧头（包含 StdId/ExtId、标准/扩展帧标志 IDE、有效长度 DLC 等）
 * @param   data    接收载荷缓冲区（有效字节数由 header->DLC 决定，范围 0~8）
 * @note    该回调在 CAN 接收中断（ISR）上下文中被调用，须快进快出，严禁阻塞或延时。
 */
using RxCallback = void (*)(CAN_HandleTypeDef*         hcan,
                            const CAN_RxHeaderTypeDef* header,
                            const uint8_t              data[MAX_DATA_SIZE]);

// =========================================================================
// 2. 初始化与回调注册接口
// =========================================================================

/**
 * @brief   向指定 CAN 总线挂载一个协议层接收回调
 * @param   hcan      目标 CAN 外设句柄（不可为空）
 * @param   callback  协议接收回调函数指针（不可为空；重复注册同一回调自动忽略）
 * @return  注册成功返回 true；参数非法、总线槽位或回调槽位已满返回 false
 * @note    同一条总线可挂载多个不同协议回调（如大疆、达妙、VESC），收到帧后依次分发。
 */
bool RegisterCallback(CAN_HandleTypeDef* hcan, RxCallback callback);

/**
 * @brief   将本驱动的 FIFO0/FIFO1 总分发入口绑定到 STM32 HAL
 * @param   hcan  目标 CAN 外设句柄（不可为空）
 * @return  两个 FIFO 回调均绑定成功返回 true，否则返回 false
 * @note    前置条件：须在 CubeMX 的 Project Manager -> Advanced Settings ->
 *          Register Callback 中启用 CAN，且在 HAL_CAN_Init() 之后、Start() 之前调用。
 */
bool InitMainCallback(CAN_HandleTypeDef* hcan);

/**
 * @brief   为指定 CAN 总线配置一个 32 位全通过滤器（接收所有标准帧与扩展帧）
 * @param   hcan        目标 CAN 外设句柄（不可为空）
 * @param   filterBank  过滤器组编号（STM32F4：CAN1 用 0~13，CAN2 须 >= 14）
 * @param   rxFifo      匹配帧导入的硬件接收 FIFO（CAN_FILTER_FIFO0 或 CAN_FILTER_FIFO1）
 * @return  HAL 配置成功返回 true，否则返回 false
 * @note    STM32 CAN 默认过滤器全部关闭，未配置过滤器时硬件不会接收任何帧。
 */
bool ConfigFilterAcceptAll(CAN_HandleTypeDef* hcan,
                           uint32_t           filterBank = 0U,
                           uint32_t           rxFifo     = CAN_FILTER_FIFO0);

/**
 * @brief   启动 CAN 外设并开启指定接收中断通知
 * @param   hcan       目标 CAN 外设句柄（不可为空）
 * @param   activeITs  需要使能的 HAL CAN 中断位掩码（默认开启 FIFO0 新消息中断）
 * @return  启动且开启中断成功返回 true，否则返回 false
 * @note    推荐调用顺序：RegisterCallback() -> InitMainCallback() -> 过滤器配置 -> Start()。
 */
bool Start(CAN_HandleTypeDef* hcan, uint32_t activeITs = CAN_IT_RX_FIFO0_MSG_PENDING);

// =========================================================================
// 3. 数据发送接口
// =========================================================================

/**
 * @brief   发送一帧完整自定义的经典 CAN 报文（支持标准帧与扩展帧）
 * @param   hcan    目标 CAN 外设句柄（不可为空）
 * @param   header  发送帧头（需填好 StdId/ExtId、IDE、RTR、DLC 等，DLC <= 8）
 * @param   data    待发送载荷缓冲区（DLC > 0 时不可为空）
 * @return  成功写入硬件发送邮箱返回 true；参数非法或 3 个硬件邮箱已满返回 false
 * @note    内部通过 IsrGuard 保护临界区，线程与中断上下文均可安全调用；邮箱满时不阻塞。
 */
bool SendMessage(CAN_HandleTypeDef*         hcan,
                 const CAN_TxHeaderTypeDef* header,
                 const uint8_t              data[]);

/**
 * @brief   便捷发送一帧 11 位标准数据帧
 * @param   hcan    目标 CAN 外设句柄（不可为空）
 * @param   stdId   11 位标准帧 ID（范围 0x000 ~ 0x7FF）
 * @param   data    待发送载荷缓冲区（length > 0 时不可为空）
 * @param   length  有效字节数（范围 0 ~ 8）
 * @return  成功写入硬件发送邮箱返回 true；参数越界或邮箱满返回 false
 */
bool SendStandardFrame(CAN_HandleTypeDef* hcan,
                       uint32_t           stdId,
                       const uint8_t      data[],
                       uint8_t            length);

} // namespace bsp::can
