/**
 * @file    bsp_stepper.hpp
 * @brief   步进电机驱动（STEP / DIR / EN）。只管输出脉冲，不管走没走到。
 *
 * 转速由 STEP 引脚上的方波频率决定：
 *   f_step = |rpm| / 60 * steps_per_rev
 * 所以调速只是往 PSC / ARR / CCR 里写三个数，全程不进中断，CPU 开销为零。
 *
 * @note 本类不关心位置。位置反馈由上层完成：底盘靠编码器，机械臂靠限位
 *       开关回零后再靠步数推算。
 * @warning 换向不要在满速时直接翻转：方向变的那一拍脉冲会被拉长或截短，
 *          步进电机会丢步。上层的斜率限制天然经过 0，这里不再重复处理。
 */

#ifndef __BSP_STEPPER_HPP
#define __BSP_STEPPER_HPP

#include "stm32f4xx_hal.h"

/**
 * @brief 一路步进电机的抽象：一个 PWM 通道 + 一个方向脚 + 一个使能脚。
 *
 * 多路电机就是多个实例。注意同一个定时器的不同通道共用 PSC 和 ARR，
 * 所以除夹爪外一般都要求每路独占一个定时器。
 */
class Stepper
{
public:
    /**
     * @param pulse_tim       输出 STEP 脉冲的定时器
     * @param pulse_channel   上者中作为 PWM 的通道，50% 占空比
     * @param step_clock_hz   该定时器的计数时钟。168 MHz 主频下，
     *                        APB1 的 TIM2~TIM7、TIM12~TIM14 是 84 MHz，
     *                        APB2 的 TIM1、TIM8~TIM11 是 168 MHz。
     *                        必须由调用方给常量：静态构造发生在时钟配置之前，
     *                        此时 HAL_RCC_GetPCLK1Freq() 还返回复位默认值。
     * @param dir_port        方向 GPIO 端口
     * @param dir_pin         方向 GPIO 引脚，高电平为正向
     * @param en_port         使能 GPIO 端口
     * @param en_pin          使能 GPIO 引脚，低电平有效
     * @param steps_per_rev   一圈的脉冲数 = 整步数 × 细分，例如 200 × 16 = 3200
     */
    Stepper(TIM_HandleTypeDef* pulse_tim, uint32_t pulse_channel, uint32_t step_clock_hz, GPIO_TypeDef* dir_port,
            uint16_t dir_pin, GPIO_TypeDef* en_port, uint16_t en_pin, uint32_t steps_per_rev);

    /**
     * @brief 启动 PWM（此时没有脉冲）并关断驱动器。
     * @note 驱动器复位后 EN 为低即「使能」，这里必须主动关掉，等上层发命令。
     */
    void Init(void);

    /**
     * @brief 设置目标转速，立即按新频率输出。
     * @param rpm 有符号转速，正为正向、负为反向、0 为停转，单位 rev/min（电机轴）
     */
    void SetSpeed(float rpm);

    /** @brief 停转，等价于 SetSpeed(0)。 */
    void Stop(void) { SetSpeed(0.0f); }

    /**
     * @brief 开/关驱动器。
     * @param on true 为使能，false 为关断（此时电机不保持力矩）
     */
    void Enable(bool on);

    /** @brief 回读最近一次下发的目标转速，不是实测转速。 */
    float GetTargetRpm(void) const { return target_rpm_; }

    /**
     * @brief 这一路有没有接到真实定时器。
     *
     * board.cpp 里还没接线的占位实例，pulse_tim 是 nullptr，本函数返回 false。
     * 调用方据此跳过它，而不是在 nullptr 上硬调 Init() 换一个 HardFault。
     */
    bool IsReady(void) const { return pulse_tim_ != nullptr; }

private:
    /** @brief 把 target_rpm_ 换算成「方向 + 脉冲周期」并写到硬件。 */
    void ApplyFrequency(void);

    /**
     * @brief 正转速 → 一个脉冲占多少个定时器计数。纯换算，不碰硬件。
     * @param rpm 转速绝对值，rev/min
     * @return 每个脉冲的定时器计数数
     */
    uint32_t TicksPerPulse(float rpm) const;

    /**
     * @brief 把「一个脉冲多少个计数」写进 PSC / ARR / CCR，并让新分频立即生效。
     * @param pulse_ticks 每个脉冲的定时器计数数，0 表示停转
     */
    void ProgramPulse(uint32_t pulse_ticks);

    TIM_HandleTypeDef* pulse_tim_; /**< STEP 脉冲定时器 */
    uint32_t pulse_channel_;       /**< STEP 脉冲通道 */
    uint32_t step_clock_hz_;       /**< 该定时器的计数时钟，Hz */
    GPIO_TypeDef* dir_port_;       /**< 方向端口 */
    uint16_t dir_pin_;             /**< 方向引脚 */
    GPIO_TypeDef* en_port_;        /**< 使能端口 */
    uint16_t en_pin_;              /**< 使能引脚，低有效 */
    uint32_t steps_per_rev_;       /**< 一圈的脉冲数 */

    float target_rpm_ = 0.0f;        /**< 最近一次下发的目标转速，rev/min */
    uint32_t programmed_ticks_ = 0U; /**< 已写进硬件的每脉冲计数，用于跳过重复写入 */
};

#endif // __BSP_STEPPER_HPP
