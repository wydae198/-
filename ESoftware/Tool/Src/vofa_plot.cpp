/**
 * @file    vofa_plot.cpp
 * @brief   VOFA+ JustFloat 帧的组帧与发送。
 */

#include "vofa_plot.hpp"

#include <cstring>

/** JustFloat 帧尾：0x7F800000 的小端表示，上位机靠它判断一帧结束。 */
static const uint8_t kFrameTail[kVofaFrameTailBytes] = {0x00U, 0x00U, 0x80U, 0x7FU};

/**
 * @brief 发送一帧多通道波形数据。
 *
 * 组帧只是把 float 数组原样拷到发送缓冲，再接上帧尾——Float 数组的内存布局
 * 本身就是小端连续 float，不需要逐个转换。
 *
 * @param uart  用于发送的串口
 * @param data  通道数据首地址
 * @param count 通道数，不得超过 kVofaMaxChannels
 * @note 发送缓冲是静态的，靠 Send() 的 DMA 在返回前取走内容；
 *       调用方每拍只能发一帧，否则会覆盖正在发送的上一帧。
 */
void Vofa_SendFloats(Uart& uart, const float* data, uint8_t count)
{
    static uint8_t s_tx_buf[kVofaMaxChannels * sizeof(float) + kVofaFrameTailBytes];

    const uint16_t payload = static_cast<uint16_t>(count * sizeof(float));

    std::memcpy(s_tx_buf, data, payload);
    std::memcpy(&s_tx_buf[payload], kFrameTail, kVofaFrameTailBytes);

    uart.Send(s_tx_buf, static_cast<uint16_t>(payload + kVofaFrameTailBytes));
}
