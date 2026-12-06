/**
 * @file    bsp_radar_uart.hpp
 * @brief   雷达串口的环形 DMA 端口，实现 Application 层的 IRadarPort。
 *
 * 与 bsp_uart.hpp 的区别：普通串口是「空闲中断 → 整帧入队」，雷达协议是
 * 变长 COBS 帧且可能连续到达，客户端需要自己按 DMA 写指针切帧，所以这里用
 * **循环 DMA + 写指针**，不做帧中断、不建队列。
 *
 * 本类不单向依赖 Application 的具体类：只实现 iradar_port.hpp 的纯虚接口；
 * 发送完成 / 错误通过函数指针通知组合根，由组合根转给 RadarClient，
 * 这样 BSP 里不认识 RadarClient 类型（R1）。
 *
 * @note 中断里只调用 Notify 钩子，客户端的 OnTxComplete()/OnUartError()
 *       只置标志，真正的处理延后到 Poll()。
 */

#ifndef __BSP_RADAR_UART_HPP
#define __BSP_RADAR_UART_HPP

#include <cstdint>

#include "stm32f4xx_hal.h"

#include "iradar_port.hpp"

/** 雷达链路固定波特率，8N1，与雷达固件 v1.35+ 一致。 */
constexpr uint32_t kRadarUartBaudRate = 115200U;

/**
 * @brief 一路雷达串口的 DMA 收发封装。
 */
class RadarUartPort : public IRadarPort
{
public:
    /** 中断通知钩子，运行在中断上下文，只置标志。 */
    using NotifyFn = void (*)(void* context);

    /**
     * @param huart    USART6 句柄，由 Instance/radar_board.cpp 装配
     * @param hdma_rx  循环接收 DMA 句柄
     * @param hdma_tx  普通发送 DMA 句柄
     */
    RadarUartPort(UART_HandleTypeDef* huart, DMA_HandleTypeDef* hdma_rx, DMA_HandleTypeDef* hdma_tx);

    /**
     * @brief 绑定中断通知钩子，组合根在 App_Init() 里调用一次。
     * @param tx_complete 发送完成通知
     * @param error       串口 / DMA 错误通知
     * @param context     回调上下文，通知函数自己解释
     */
    void BindNotifications(NotifyFn tx_complete, NotifyFn error, void* context);

    /** 发送完成，由 HAL_UART_TxCpltCallback 分发进来。 */
    void OnTransmitComplete(void);

    /**
     * @brief 串口错误，由 HAL_UART_ErrorCallback 分发进来。
     * @param hal_error_code HAL 的 huart->ErrorCode
     */
    void OnError(uint32_t hal_error_code);

    /** 回读最近一次 HAL 错误码，错误钩子用它取详情。 */
    uint32_t GetLastErrorCode(void) const { return last_error_code_; }

    /** 三个句柄都齐备才允许挂 DMA；未接线时全部为 nullptr。 */
    bool IsReady(void) const;

    /** 回读 USART 句柄，供板级中断分发按句柄认回实例。 */
    UART_HandleTypeDef* Handle(void) const { return huart_; }

    /* ---- IRadarPort ---- */

    /** @brief 返回 CMSIS-RTOS 毫秒 tick，允许 uint32 自然回绕。 */
    uint32_t GetTickMs(void) const override;

    /** @brief 中止当前 DMA 发送。 */
    void AbortTransmit(void) override;

    /**
     * @brief 回报循环 DMA 的写指针，范围 [0, buffer_size]。
     * @param buffer_size 客户端传入的环形缓冲长度
     */
    uint16_t GetReceivePosition(uint16_t buffer_size) const override;

    /** @brief 接收 DMA 是否仍处于挂起状态。 */
    bool ReceiveIsActive(void) const override;

    /** @brief 挂上循环接收 DMA，成功返回 true。 */
    bool StartReceive(uint8_t* buffer, uint16_t size) override;

    /** @brief 启动一次非阻塞 DMA 发送。 */
    bool StartTransmit(const uint8_t* data, uint16_t size) override;

    /** @brief 进临界区，返回供 ExitCritical 还原的 PRIMASK。 */
    uint32_t EnterCritical(void) override;

    /** @brief 退出临界区。 */
    void ExitCritical(uint32_t key) override;

private:
    UART_HandleTypeDef* huart_;  /**< USART6 句柄 */
    DMA_HandleTypeDef* hdma_rx_; /**< 循环接收 DMA 句柄 */
    DMA_HandleTypeDef* hdma_tx_; /**< 普通发送 DMA 句柄 */

    NotifyFn tx_complete_ = nullptr; /**< 发送完成通知 */
    NotifyFn error_ = nullptr;       /**< 错误通知 */
    void* context_ = nullptr;        /**< 通知上下文 */

    volatile uint32_t last_error_code_ = 0U; /**< 最近一次 HAL 错误码 */
};

#endif // __BSP_RADAR_UART_HPP
