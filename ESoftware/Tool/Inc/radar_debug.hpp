/**
 * @file    radar_debug.hpp
 * @brief   雷达低频诊断：复用上位机串口，不另建调试队列。
 *
 * 例程的 demo_console 用 USART2 + 32×192 B 队列，占 RAM 且不适配本板
 * （修改.md §6：调试日志走现有通道）。这里只在 1 Hz 打一行状态，
 * Application 填快照，Tool 负责节流和格式化，两者不互相 include。
 */

#ifndef __RADAR_DEBUG_HPP
#define __RADAR_DEBUG_HPP

#include <cstdint>

#include "bsp_uart.hpp"

/** 诊断输出周期，毫秒。 */
constexpr uint32_t kRadarDebugPeriodMs = 1000U;

/**
 * @brief 一帧诊断快照，由组合根从 RadarClient / RadarEventSink 取值填入。
 */
struct RadarDebugSnapshot
{
    bool enabled = false;         /**< RADAR_ENABLE 是否为 1 */
    bool ready = false;           /**< 雷达是否 READY */
    uint8_t link_state = 0U;      /**< RadarLinkState 的数值 */
    uint8_t obstacle_count = 0U;  /**< 最近一次障碍数 */
    uint32_t age_ms = 0U;         /**< 结果年龄；UINT32_MAX 表示没收到过 */
    uint16_t error_count = 0U;    /**< 累计错误数 */
    uint8_t last_error_kind = 0U; /**< 最近一次错误类别 */
};

/**
 * @brief 绑定输出串口，App_Init() 调一次。
 * @param uart 上位机串口，通常是 g_uart
 */
void RadarDebug_Init(Uart& uart);

/**
 * @brief 按周期输出一行诊断，非阻塞。
 * @param now_ms   当前 tick，与快照同源
 * @param snapshot 本拍的雷达状态
 */
void RadarDebug_Update(uint32_t now_ms, const RadarDebugSnapshot& snapshot);

/**
 * @brief 立即输出一整块文本（给一次性扫描探针打坐标表用）。
 *
 * @note DMA 发送只留指针不留副本：调用方的 text 缓冲必须在发送完成前保持有效。
 *       雷达扫描探针用的是静态缓冲，满足这一条。
 * @param text 以 '\\0' 结尾的文本
 */
void RadarDebug_PrintText(const char* text);

#endif // __RADAR_DEBUG_HPP
