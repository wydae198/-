/**
 * @file    bsp_stepper.cpp
 * @brief   步进电机驱动的实现：把转速换算成 PWM 的 PSC / ARR / CCR。
 */

#include "bsp_stepper.hpp"

/** 16 位计数器的完整周期数：ARR 最大 65535，一周期共 65536 个计数。 */
constexpr uint32_t kCounterRange = 65536U;

/**
 * @brief 构造，只保存参数，不碰硬件。
 *
 * @param pulse_tim       输出 STEP 脉冲的定时器
 * @param pulse_channel   上者中作为 PWM 的通道
 * @param step_clock_hz   该定时器的计数时钟，Hz
 * @param dir_port        方向 GPIO 端口
 * @param dir_pin         方向 GPIO 引脚
 * @param en_port         使能 GPIO 端口
 * @param en_pin          使能 GPIO 引脚
 * @param steps_per_rev   一圈的脉冲数
 */
Stepper::Stepper(TIM_HandleTypeDef* pulse_tim, uint32_t pulse_channel, uint32_t step_clock_hz, GPIO_TypeDef* dir_port,
                 uint16_t dir_pin, GPIO_TypeDef* en_port, uint16_t en_pin, uint32_t steps_per_rev)
    : pulse_tim_(pulse_tim),
      pulse_channel_(pulse_channel),
      step_clock_hz_(step_clock_hz),
      dir_port_(dir_port),
      dir_pin_(dir_pin),
      en_port_(en_port),
      en_pin_(en_pin),
      steps_per_rev_(steps_per_rev)
{
}

/**
 * @brief 启动 PWM 并关断驱动器。
 *
 * 直接开通道即可：CCR 复位值就是 0，启动瞬间 STEP 是静止电平，不会多走一步。
 */
void Stepper::Init(void)
{
    HAL_TIM_PWM_Start(pulse_tim_, pulse_channel_);

    /* EN 低有效，复位后引脚为低即「使能」，先把驱动器关掉等上层发命令 */
    Enable(false);
}

/**
 * @brief 设置目标转速。
 *
 * @param rpm 有符号转速，rev/min（电机轴）
 */
void Stepper::SetSpeed(float rpm)
{
    target_rpm_ = rpm;
    ApplyFrequency();
}

/**
 * @brief 开/关驱动器。
 *
 * @param on true 为使能（EN 拉低），false 为关断（EN 拉高）
 */
void Stepper::Enable(bool on)
{
    HAL_GPIO_WritePin(en_port_, en_pin_, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

/**
 * @brief 把 target_rpm_ 换算成方向 + 脉冲周期并写到硬件。
 *
 * 方向脚只在非零转速时改写，停转时保持上一次的方向，下次启动不会多一次翻转。
 */
void Stepper::ApplyFrequency(void)
{
    const float rpm = target_rpm_;

    /* 停转：占空比清零，STEP 保持低电平。定时器继续跑，下次改频率不用重启 */
    if (rpm == 0.0f)
    {
        ProgramPulse(0U);
        return;
    }

    const bool forward = (rpm > 0.0f);
    HAL_GPIO_WritePin(dir_port_, dir_pin_, forward ? GPIO_PIN_SET : GPIO_PIN_RESET);

    ProgramPulse(TicksPerPulse(forward ? rpm : -rpm));
}

/**
 * @brief 正转速 → 一个脉冲占多少个定时器计数。
 *
 * rpm → 每秒多少个脉冲 → 每个脉冲占多少个定时器计数。
 * 加 0.5 再截断相当于四舍五入，避免低频时周期被系统性截短。
 *
 * @param rpm 转速绝对值，rev/min
 * @return 每个脉冲的定时器计数数
 */
uint32_t Stepper::TicksPerPulse(float rpm) const
{
    const float steps_per_second = rpm * static_cast<float>(steps_per_rev_) / 60.0f;
    return static_cast<uint32_t>(static_cast<float>(step_clock_hz_) / steps_per_second + 0.5f);
}

/**
 * @brief 把脉冲周期写进 PSC / ARR / CCR。
 *
 * 低速时一个脉冲的计数会超过 16 位 ARR：先分频，再把剩下的填进 ARR。
 * 分频只有 1、2、3… 这些整数，低频段的实际频率会有量化误差，但步进电机
 * 只在起步和停车时处于这个区间，不影响定位精度。
 *
 * @param pulse_ticks 每个脉冲的定时器计数数，0 表示停转
 */
void Stepper::ProgramPulse(uint32_t pulse_ticks)
{
    /* 周期没变就什么都不写。写寄存器本身不贵，贵在后面那次 UE：
     * 它会把计数器清零、截断正在输出的那个脉冲，匀速时每拍触发一次就是持续抖动 */
    if (pulse_ticks == programmed_ticks_)
    {
        return;
    }

    programmed_ticks_ = pulse_ticks;

    if (pulse_ticks == 0U)
    {
        __HAL_TIM_SET_COMPARE(pulse_tim_, pulse_channel_, 0U);
        return;
    }

    /* 向上取整：一整个脉冲放不进一个计数周期时，先分频再填 ARR */
    const uint32_t prescaler = (pulse_ticks + kCounterRange - 1U) / kCounterRange;
    const uint32_t period = pulse_ticks / prescaler;

    __HAL_TIM_SET_PRESCALER(pulse_tim_, prescaler - 1U);
    __HAL_TIM_SET_AUTORELOAD(pulse_tim_, period - 1U);
    __HAL_TIM_SET_COMPARE(pulse_tim_, pulse_channel_, period / 2U);

    /* PSC 是影子寄存器，写进去要等下一次更新事件才生效；
     * 手动产生一次 UE，让新的分频立即作用到下一拍 */
    pulse_tim_->Instance->EGR = TIM_EGR_UG;
}
