/**
 * @file    bsp_radar_uart.cpp
 * @brief   雷达串口环形 DMA 的实现。
 *
 * 不用例程 `radar_uart_port.c` 里直写 dma->State / RxXferCount 的做法（L1）：
 * 这里只用 HAL 公开 API —— AbortReceive + Receive_DMA。DMA 循环模式在
 * Instance/radar_board.cpp 里初始化，本文件只负责挂起与回报写指针。
 */

#include "bsp_radar_uart.hpp"

#include "cmsis_os2.h"

/**
 * @brief 构造，只保存三个句柄。
 *
 * @param huart    USART6 句柄
 * @param hdma_rx  循环接收 DMA 句柄
 * @param hdma_tx  普通发送 DMA 句柄
 */
RadarUartPort::RadarUartPort(UART_HandleTypeDef* huart, DMA_HandleTypeDef* hdma_rx, DMA_HandleTypeDef* hdma_tx)
    : huart_(huart),
      hdma_rx_(hdma_rx),
      hdma_tx_(hdma_tx)
{
}

/**
 * @brief 绑定中断通知钩子。
 */
void RadarUartPort::BindNotifications(NotifyFn tx_complete, NotifyFn error, void* context)
{
    tx_complete_ = tx_complete;
    error_ = error;
    context_ = context;
}

/**
 * @brief 三个句柄齐备才算接线完成。
 */
bool RadarUartPort::IsReady(void) const
{
    return (huart_ != nullptr) && (hdma_rx_ != nullptr) && (hdma_tx_ != nullptr);
}

/**
 * @brief 发送完成中断入口：只通知，不碰客户端状态。
 */
void RadarUartPort::OnTransmitComplete(void)
{
    if (tx_complete_ != nullptr)
    {
        tx_complete_(context_);
    }
}

/**
 * @brief 错误中断入口：存错误码后通知。
 */
void RadarUartPort::OnError(uint32_t hal_error_code)
{
    last_error_code_ = hal_error_code;

    if (error_ != nullptr)
    {
        error_(context_);
    }
}

/**
 * @brief CMSIS-RTOS tick，配置里 1 tick = 1 ms。
 */
uint32_t RadarUartPort::GetTickMs(void) const
{
    return osKernelGetTickCount();
}

/**
 * @brief 中止 DMA 发送，断链时由客户端调用。
 */
void RadarUartPort::AbortTransmit(void)
{
    if (IsReady())
    {
        (void)HAL_UART_AbortTransmit(huart_);
    }
}

/**
 * @brief 循环 DMA 的写指针 = 缓冲长度 - NDTR。
 *
 * NDTR 剩余 0 时返回 size，客户端的 ServiceRx() 把「等于 size」当作一圈末尾，
 * 下一拍 NDTR 变了再消费，不会漏字节。
 *
 * @param buffer_size 客户端环形缓冲长度
 */
uint16_t RadarUartPort::GetReceivePosition(uint16_t buffer_size) const
{
    if (!IsReady() || (buffer_size == 0U))
    {
        return 0U;
    }

    const uint32_t remaining = __HAL_DMA_GET_COUNTER(hdma_rx_);
    return (remaining >= buffer_size) ? 0U : static_cast<uint16_t>(buffer_size - remaining);
}

/**
 * @brief RxState 不在 READY 就认为接收还挂着。
 */
bool RadarUartPort::ReceiveIsActive(void) const
{
    return IsReady() && (huart_->RxState != HAL_UART_STATE_READY);
}

/**
 * @brief 挂上循环接收 DMA。
 *
 * 上一次接收可能异常残留，先用 HAL 官方 Abort 序列清干净；Abort 失败就不挂，
 * 客户端会在 100 ms 限速后重试。
 *
 * @param buffer 客户端持有的环形缓冲
 * @param size   缓冲长度
 */
bool RadarUartPort::StartReceive(uint8_t* buffer, uint16_t size)
{
    if (!IsReady() || (buffer == nullptr) || (size == 0U))
    {
        return false;
    }

    if (huart_->RxState != HAL_UART_STATE_READY)
    {
        if (HAL_UART_AbortReceive(huart_) != HAL_OK)
        {
            return false;
        }
    }

    return HAL_UART_Receive_DMA(huart_, buffer, size) == HAL_OK;
}

/**
 * @brief 非阻塞 DMA 发送。
 */
bool RadarUartPort::StartTransmit(const uint8_t* data, uint16_t size)
{
    if (!IsReady() || (data == nullptr) || (size == 0U))
    {
        return false;
    }

    return HAL_UART_Transmit_DMA(huart_, const_cast<uint8_t*>(data), size) == HAL_OK;
}

/**
 * @brief 关全局中断并返回原 PRIMASK。
 */
uint32_t RadarUartPort::EnterCritical(void)
{
    const uint32_t key = __get_PRIMASK();
    __disable_irq();
    return key;
}

/**
 * @brief 用 EnterCritical() 返回的键恢复中断。
 */
void RadarUartPort::ExitCritical(uint32_t key)
{
    __set_PRIMASK(key);
}
