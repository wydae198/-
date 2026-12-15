/**
 * @file    vision.cpp
 * @brief   视觉帧的收取与解析。
 */

#include "device/vision.hpp"

#include <cstring>

/**
 * @brief 绑定接收队列。
 *
 * @param rx_queue 由 `App_Init()` 创建，元素类型必须是 `Uart::Frame`
 */
void Vision::Init(osMessageQueueId_t rx_queue)
{
    rx_queue_ = rx_queue;
}

/**
 * @brief 把队列里积压的帧全部解析掉。
 *
 * 一次抽干而不是只取一帧：视觉 30~60 Hz、控制 100 Hz，队列里时常有积压，
 * 只取一帧会让位置信息越来越滞后。
 */
void Vision::Update(void)
{
    Uart::Frame frame;

    while (osMessageQueueGet(rx_queue_, &frame, nullptr, 0U) == osOK)
    {
        Parse(frame);
    }
}

/**
 * @brief 取视觉读到的任务码。
 *
 * @param buffer 输出缓冲
 * @param size   缓冲容量，含结尾 0
 * @return 已收到任务码返回 true，还没收到返回 false
 */
bool Vision::GetTaskCode(char* buffer, uint8_t size) const
{
    if (task_code_[0] == '\0')
    {
        return false;
    }

    const std::size_t len = std::strlen(task_code_);
    const std::size_t copy = (len < size) ? len : static_cast<std::size_t>(size - 1U);

    std::memcpy(buffer, task_code_, copy);
    buffer[copy] = '\0';
    return true;
}

/**
 * @brief 最近 `kVisionTimeoutMs` 内是否收到过有效帧。
 */
bool Vision::IsOnline(void) const
{
    return (osKernelGetTickCount() - last_rx_tick_) < kVisionTimeoutMs;
}

/**
 * @brief 解析一帧。
 *
 * @param frame 从队列取出的一帧
 * @todo 帧格式 `0xAA 0x55 | TYPE | LEN | PAYLOAD | CRC16`，
 *       TYPE 0x01 = 物料坐标，TYPE 0x02 = 任务码 ASCII。
 *       校验不过直接丢帧，不要在这里重传；
 *       只有解析成功才更新 `last_rx_tick_`——在线状态以收到有效帧为准。
 */
void Vision::Parse(const Uart::Frame& frame)
{
    (void)frame;
}
