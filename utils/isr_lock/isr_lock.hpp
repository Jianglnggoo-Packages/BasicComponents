/**
 * @file isr_lock.hpp
 * @author Jiang Ling (Jianglnggoo@gmail.com)
 * @brief 基于CMSIS PRIMASK的可嵌套中断临界区(RAII封装)
 * @version 0.1
 * @date 2026-12-13
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#pragma once

#include <cstdint>

extern "C"
{
    // CMSIS-Core 编译器兼容头：抹平 GCC/Keil 差异，提供 PRIMASK、开关中断与内存屏障接口
    #include "cmsis_compiler.h"
}

namespace utils
{

// =========================================================================
// 1. 底层中断开关（保存/恢复 PRIMASK，支持嵌套）
// =========================================================================

/**
 * @brief   关闭可屏蔽中断并保存进入前的 PRIMASK 状态
 * @return  进入临界区前的 PRIMASK 原值，须成对传给 UnlockIsr() 恢复
 * @note    inline 允许被多个 .cpp 包含而不重定义；noexcept 承诺不抛异常。
 *          临界区须保持极短（微秒级），严禁在关中断期间阻塞延时。
 */
inline uint32_t LockIsr() noexcept
{
    // PRIMASK 是 CPU 全局中断总开关（0=允许中断，1=屏蔽普通 ISR），先保存原值以支持嵌套
    const uint32_t primask = __get_PRIMASK();
    __disable_irq(); // 将 PRIMASK 置 1，屏蔽所有普通可屏蔽中断
    __DSB();         // 数据同步屏障：确保状态修改彻底生效
    __ISB();         // 指令同步屏障：清空预取流水线，确保后续临界区指令在关中断后执行
    return primask;
}

/**
 * @brief   按保存的 PRIMASK 原值恢复中断状态
 * @param   primask  由配对的 LockIsr() 返回的原状态值
 */
inline void UnlockIsr(const uint32_t primask) noexcept
{
    __DSB();                // 数据同步屏障：确保临界区内的内存/寄存器修改全部落盘
    __ISB();                // 指令同步屏障：防止后续指令提前越界执行
    __set_PRIMASK(primask); // 按原值恢复 PRIMASK（若外层本就关着中断，则继续保持关闭）
}

// =========================================================================
// 2. RAII 自动中断锁（进作用域自动关中断，出作用域自动恢复）
// =========================================================================

/**
 * @brief   基于作用域的 RAII 中断临界区守卫
 * @note    构造时自动关中断，离开作用域（含提前 return）时由析构函数自动恢复，
 *          防止漏解锁导致系统死锁；禁止拷贝和移动以避免重复解锁。
 */
class IsrGuard
{
public:
    IsrGuard() noexcept : primask_(LockIsr()) {}
    ~IsrGuard() noexcept { UnlockIsr(primask_); }

    IsrGuard(const IsrGuard&)            = delete;
    IsrGuard& operator=(const IsrGuard&) = delete;
    IsrGuard(IsrGuard&&)                 = delete;
    IsrGuard& operator=(IsrGuard&&)      = delete;

private:
    uint32_t primask_{ 0U }; ///< 进入临界区前保存的 PRIMASK 原值
};

} // namespace utils

