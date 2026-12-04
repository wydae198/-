/**
 * @file    bsp_gpio.hpp
 * @brief   通用数字量输入输出。
 *
 * 限位开关、按键用 DigitalIn；补光灯、指示灯、继电器用 DigitalOut。
 * 极性由构造参数决定，业务侧读到的永远是「逻辑上的有效 / 无效」，
 * 不必关心硬件是高有效还是低有效。
 */

#ifndef __BSP_GPIO_HPP
#define __BSP_GPIO_HPP

#include "stm32f4xx_hal.h"

/**
 * @brief 一路数字输入，带可配置的有效电平。
 */
class DigitalIn
{
public:
    /**
     * @param port       输入端口
     * @param pin        输入引脚
     * @param active_low true 表示低电平为「有效」，适用于开关另一端接地、
     *                   按下时把引脚拉低、且硬件上拉了的情况
     */
    DigitalIn(GPIO_TypeDef* port, uint16_t pin, bool active_low = false);

    /**
     * @brief 读取逻辑状态。
     * @return 有效返回 true，已按 active_low 转换过极性
     */
    bool Read(void) const;

private:
    GPIO_TypeDef* port_; /**< 输入端口 */
    uint16_t pin_;       /**< 输入引脚 */
    bool active_low_;    /**< 低电平是否为有效 */
};

/**
 * @brief 一路数字输出。
 *
 * 内部保存的永远是「逻辑 1」，不关心外部是高有效还是加了三极管反相。
 */
class DigitalOut
{
public:
    /**
     * @param port 输出端口
     * @param pin  输出引脚
     */
    DigitalOut(GPIO_TypeDef* port, uint16_t pin);

    /**
     * @brief 设置输出电平。
     * @param on true 输出高电平，false 输出低电平
     */
    void Set(bool on);

    /**
     * @brief 回读引脚当前电平。
     * @return 高电平返回 true
     */
    bool Get(void) const;

private:
    GPIO_TypeDef* port_; /**< 输出端口 */
    uint16_t pin_;       /**< 输出引脚 */
};

#endif // __BSP_GPIO_HPP
