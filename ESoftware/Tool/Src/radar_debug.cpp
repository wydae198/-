/**
 * @file    radar_debug.cpp
 * @brief   雷达诊断行的节流与输出。
 */

#include "radar_debug.hpp"

#include <cstdio>
#include <cstring>

/* DMA 发送只留指针不留副本，缓冲必须是静态的，且下一帧要等 1 s。 */
static char s_line[128] = {};
static Uart* s_uart = nullptr;
static uint32_t s_next_ms = 0U;

/**
 * @brief 绑定输出串口。
 */
void RadarDebug_Init(Uart& uart)
{
    s_uart = &uart;
    s_next_ms = 0U;
}

/**
 * @brief 1 Hz 输出一行；用有符号差值判断到期，tick 回绕安全。
 */
void RadarDebug_Update(uint32_t now_ms, const RadarDebugSnapshot& snapshot)
{
    if (s_uart == nullptr)
    {
        return;
    }

    if (static_cast<int32_t>(now_ms - s_next_ms) < 0)
    {
        return;
    }
    s_next_ms = now_ms + kRadarDebugPeriodMs;

    if (!snapshot.enabled)
    {
        (void)std::snprintf(s_line, sizeof(s_line), "RADAR off\r\n");
    }
    else
    {
        (void)std::snprintf(
            s_line, sizeof(s_line), "RADAR ready=%d link=%u obs=%u age=%lu err=%u/%u\r\n", snapshot.ready ? 1 : 0,
            static_cast<unsigned int>(snapshot.link_state), static_cast<unsigned int>(snapshot.obstacle_count),
            static_cast<unsigned long>(snapshot.age_ms), static_cast<unsigned int>(snapshot.last_error_kind),
            static_cast<unsigned int>(snapshot.error_count));
    }

    const uint16_t length = static_cast<uint16_t>(std::strlen(s_line));
    s_uart->Send(reinterpret_cast<const uint8_t*>(s_line), length);
}

/**
 * @brief 立即输出一整块文本，不经过 1 Hz 节流。
 */
void RadarDebug_PrintText(const char* text)
{
    if (s_uart == nullptr || text == nullptr)
        return;

    const uint16_t length = static_cast<uint16_t>(std::strlen(text));
    if (length == 0U)
        return;
    s_uart->Send(reinterpret_cast<const uint8_t*>(text), length);
}
