/**
 * @file    bsp_uart.hpp
 * @brief   串口（DMA 接收 + 空闲中断，按帧投递到队列）。
 *
 * 一个实例对应一个 UART。「哪一路串口接在哪里」是板级事实，由 board.cpp
 * 持有；中断进来时由板级层的分发函数按句柄认回实例，再调 OnRxEvent()。
 *
 * 接收策略：HAL_UARTEx_ReceiveToIdle_DMA 收到「空闲」就回调一次，回调里把
 * 这一坨字节打包成 Frame 塞进队列，然后重新挂上 DMA。如果重新挂载失败
 * （发送正占用 HAL 的 Lock），由 Service() 兜底补挂。
 */

#ifndef __BSP_UART_HPP
#define __BSP_UART_HPP

#include <cstdint>

#include "stm32f4xx_hal.h"
#include "cmsis_os2.h"

/** 单帧最大字节数。串口协议的最大帧长决定这个值，不要随意调大。 */
constexpr uint16_t kUartFrameBytes = 32;

/**
 * @brief 一路串口的收发封装。
 *
 * 发送走 DMA，不阻塞；接收靠中断把整帧塞进队列，业务侧自己取。
 */
class Uart
{
public:
    /**
     * @brief 一帧收到的原始字节。
     *
     * @note len 是实际收到的字节数，最大 kUartFrameBytes；定长数组可以直接
     *       放进 FreeRTOS 队列按值传递，接收方不需要关心生命周期。
     */
    struct Frame
    {
        uint16_t len;                  /**< 实际收到的字节数 */
        uint8_t data[kUartFrameBytes]; /**< 原始字节，未做协议解析 */
    };

    /**
     * @param huart 底层 UART 句柄
     */
    explicit Uart(UART_HandleTypeDef* huart);

    /**
     * @brief 绑定接收队列并挂上第一个 DMA 请求。
     * @param rx_queue 由板级装配创建，元素类型必须是 Frame
     */
    void Init(osMessageQueueId_t rx_queue);

    /**
     * @brief 设备维护：接收通道自愈，正常时是空操作。
     * @note 每拍调用一次，放在控制循环开头。
     */
    void Service(void);

    /**
     * @brief 通过 DMA 发送一段字节，不阻塞。
     * @param data 待发送数据
     * @param size 字节数
     */
    void Send(const uint8_t* data, uint16_t size);

    /**
     * @brief 收到一帧时的处理，由中断回调分发进来。
     * @param size 本帧字节数
     * @warning 运行在中断上下文，不要在业务里直接调。
     */
    void OnRxEvent(uint16_t size);

    /**
     * @brief 回读底层句柄。
     * @return 构造时传入的 UART 句柄
     * @note 板级层的串口中断分发靠它把 huart 认回是哪一路。
     */
    UART_HandleTypeDef* Handle(void) const { return huart_; }

private:
    UART_HandleTypeDef* huart_;             /**< 底层 UART 句柄 */
    osMessageQueueId_t rx_queue_ = nullptr; /**< 接收帧队列 */
    uint8_t rx_buf_[kUartFrameBytes] = {};  /**< DMA 落点缓冲 */
};

#endif // __BSP_UART_HPP
