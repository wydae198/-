/**
 * @file    vofa_plot.hpp
 * @brief   VOFA+ JustFloat 上位机波形：直接把 float 数组发出去，不需要协议头。
 *
 * 帧内容 = N 个小端 float + 4 字节帧尾 00 00 80 7F，总共 4N + 4 字节。
 * 上位机按通道数解析，所以同一份固件改通道数时，VOFA+ 里也要同步改元素个数。
 *
 * @note 依赖 Cortex-M 的小端字节序，移植到大端平台需要逐字节翻转。
 */

#ifndef __VOFA_PLOT_HPP
#define __VOFA_PLOT_HPP

#include <cstdint>

#include "bsp_uart.hpp"

/** 一次最多发送的通道数，决定内部发送缓冲的大小。 */
constexpr uint8_t kVofaMaxChannels = 8U;

/** JustFloat 帧尾的字节数。 */
constexpr uint8_t kVofaFrameTailBytes = 4U;

/**
 * @brief 发送一帧多通道波形数据。
 * @param uart  用于发送的串口，通常是对上位机那一路
 * @param data  通道数据首地址，按 float 数组存放
 * @param count 通道数，不得超过 kVofaMaxChannels
 */
void Vofa_SendFloats(Uart& uart, const float* data, uint8_t count);

#endif // __VOFA_PLOT_HPP
