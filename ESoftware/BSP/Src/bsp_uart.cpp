/**
 * @file    bsp_uart.cpp
 * @brief   串口实例登记、中断分发与 DMA 收发。
 */

#include "bsp_uart.hpp"

#include <cstring>

/**
 * @brief 构造，只保存句柄。
 *
 * @param huart 底层 UART 句柄
 */
Uart::Uart(UART_HandleTypeDef* huart)
    : huart_(huart)
{
}

/**
 * @brief 绑定接收队列并挂上第一个 DMA 请求。
 *
 * @param rx_queue 接收帧队列，元素类型必须是 Frame
 */
void Uart::Init(osMessageQueueId_t rx_queue)
{
    rx_queue_ = rx_queue;
    HAL_UARTEx_ReceiveToIdle_DMA(huart_, rx_buf_, kUartFrameBytes);
}

/**
 * @brief 接收通道自愈。
 *
 * 上一次重新挂载失败时（HAL Lock 被发送占用），这里补挂。
 * 串口空闲时 RxState 一直是 READY，所以正常情况下这是个空操作。
 */
void Uart::Service(void)
{
    if (huart_->RxState == HAL_UART_STATE_READY)
    {
        HAL_UARTEx_ReceiveToIdle_DMA(huart_, rx_buf_, kUartFrameBytes);
    }
}

/**
 * @brief 通过 DMA 发送一段字节。
 *
 * @param data 待发送数据
 * @param size 字节数
 */
void Uart::Send(const uint8_t* data, uint16_t size)
{
    HAL_UART_Transmit_DMA(huart_, const_cast<uint8_t*>(data), size);
}

/**
 * @brief 把收到的字节打包成 Frame 投递给业务，然后重新挂上 DMA。
 *
 * @param size 本帧字节数
 * @note 队列满就丢弃本帧：串口是尽力而为，业务侧靠超时判断是否丢包。
 */
void Uart::OnRxEvent(uint16_t size)
{
    Frame frame{};
    frame.len = size;
    std::memcpy(frame.data, rx_buf_, size);

    osMessageQueuePut(rx_queue_, &frame, 0U, 0U);

    HAL_UARTEx_ReceiveToIdle_DMA(huart_, rx_buf_, kUartFrameBytes);
}
