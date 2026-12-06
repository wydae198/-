/**
 * @file    iradar_port.hpp
 * @brief   雷达串口通道抽象——把 HAL / DMA 依赖挡在 Application 之外。
 *
 * 例程的 `radar_uart_port.c` 直接调用 HAL 句柄，不能照搬（修改.md §6）。
 * 这里的接口只描述「客户端需要串口做什么」，具体实现由板级层提供，
 * 在 app_runtime.cpp 注入。主机单测可实现一个假端口验状态机，无需硬件。
 *
 * @note Receive 用 DMA 环形缓冲：客户端持有缓冲数组，端口只负责往里写并
 *       回报写指针。这样客户端能自己算「软件读到了哪」，不依赖帧中断。
 */

#ifndef __IRADAR_PORT_HPP
#define __IRADAR_PORT_HPP

#include <cstdint>

class IRadarPort
{
public:
    virtual ~IRadarPort() = default;

    /** 返回毫秒 tick，允许 uint32 自然回绕（时间比较用有符号差值）。 */
    virtual uint32_t GetTickMs() const = 0;

    /** 中止当前 DMA 发送。断链时调用。 */
    virtual void AbortTransmit() = 0;

    /**
     * 回报 DMA 当前写到了缓冲区的哪个位置，范围 [0, buffer_size)。
     * 客户端据此算出相对上次读位置有哪些新字节。
     */
    virtual uint16_t GetReceivePosition(uint16_t buffer_size) const = 0;

    /** 接收通道是否仍处于 DMA 挂起状态。false 时客户端会按限速重启。 */
    virtual bool ReceiveIsActive() const = 0;

    /** 挂上环形接收 DMA。成功返回 true。 */
    virtual bool StartReceive(uint8_t* buffer, uint16_t size) = 0;

    /** 启动一次非阻塞发送。成功返回 true；完成由 OnTxComplete() 通知。 */
    virtual bool StartTransmit(const uint8_t* data, uint16_t size) = 0;

    /** 进入临界区，返回供 ExitCritical 还原的键。 */
    virtual uint32_t EnterCritical() = 0;
    /** 退出临界区。 */
    virtual void ExitCritical(uint32_t key) = 0;
};

#endif // __IRADAR_PORT_HPP
