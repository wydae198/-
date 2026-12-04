/**
 * @file    bsp_gpio.cpp
 * @brief   数字输入输出的极性与读写的实现。
 */

#include "bsp_gpio.hpp"

/**
 * @brief 构造一路数字输入。
 *
 * @param port       输入端口
 * @param pin        输入引脚
 * @param active_low 低电平是否为有效
 */
DigitalIn::DigitalIn(GPIO_TypeDef* port, uint16_t pin, bool active_low)
    : port_(port),
      pin_(pin),
      active_low_(active_low)
{
}

/**
 * @brief 读取逻辑状态。
 *
 * @return 有效返回 true，已按 active_low 转换过极性
 */
bool DigitalIn::Read(void) const
{
    const bool high = (HAL_GPIO_ReadPin(port_, pin_) == GPIO_PIN_SET);
    return active_low_ ? !high : high;
}

/**
 * @brief 构造一路数字输出。
 *
 * @param port 输出端口
 * @param pin  输出引脚
 */
DigitalOut::DigitalOut(GPIO_TypeDef* port, uint16_t pin)
    : port_(port),
      pin_(pin)
{
}

/**
 * @brief 设置输出电平。
 *
 * @param on true 输出高电平，false 输出低电平
 */
void DigitalOut::Set(bool on)
{
    HAL_GPIO_WritePin(port_, pin_, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/**
 * @brief 回读引脚当前电平。
 *
 * @return 高电平返回 true
 */
bool DigitalOut::Get(void) const
{
    return HAL_GPIO_ReadPin(port_, pin_) == GPIO_PIN_SET;
}
