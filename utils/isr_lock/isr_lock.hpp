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
    #include "cmsis_compiler.h"
}

namespace utils
{
//================================================================
//1.底层中断开关（保存/恢复 PRIMASK，支持嵌套）
//================================================================
inline uint32_t LockIsr() noexcept
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    __DSB();
    __ISB();
    return primask;
}

inline void UnlockIsr(const uint32_t primask) noexcept
{
    __DSB();
    __ISB();
    __set_PRIMASK(primask);
}

//================================================================
//2.RAII 自动中断锁（进作用域自动关中断。出作用域自动恢复）
//================================================================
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
    uint32_t primask_{0U};
};

}
