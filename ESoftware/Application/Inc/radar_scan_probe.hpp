/**
 * @file    radar_scan_probe.hpp
 * @brief   测距探针：仿照例程 demos/demo_scan_once.c 的流程，READY 后自动提交
 *          扫描，收到障碍结果就打印「坐标 + 到雷达中心的距离」表。
 *
 * 用途：硬件调试期确认两件事——雷达上报的障碍坐标是否正确、固定范围内
 *       物体离雷达中心到底多远。每行除 x/y 外还给出 dist（mm）、bearing
 *       （度）和 in（是否落在设定范围内），末尾一行 SUMMARY 给出范围内
 *       目标数与最近距离，便于直接对照卷尺读数。
 *
 * 与例程的差异：例程用回调表收结果，本探针只读 RadarEventSink 的快照，
 * 靠 scan_sequence_ 变化判断「新结果到达」，因此不占用 RadarClient 的
 * 唯一事件注入位（那个位置留给 RadarEventSink，诊断与新鲜度都靠它）。
 *
 * 打印用函数指针注入，本类只依赖 Application / Algorithm 内部类型（R2/R3）：
 * 组合根把 Tool 层的输出函数绑进来，探针不认识 Uart 硬件。
 */

#ifndef __RADAR_SCAN_PROBE_HPP
#define __RADAR_SCAN_PROBE_HPP

#include <cstdint>

#include "radar_client.hpp"
#include "radar_events.hpp"
#include "radar_range.hpp"

/**
 * @brief 扫描 + 坐标距离表输出探针。
 */
class RadarScanProbe
{
public:
    /** @brief 输出一整块文本的函数，由组合根注入（通常是 Tool 层打印函数）。 */
    using PrintFn = void (*)(const char* text);

    /**
     * @brief 绑定客户端、结果快照、输出函数与探测参数；不启动扫描。
     * @param client     已 Init 的雷达客户端
     * @param sink       同一次装配的事件快照
     * @param print      坐标表输出函数，可为 nullptr（只扫描不打印）
     * @param range      探测范围，只有区间内的目标计入 SUMMARY
     * @param scan_limit 连续扫描次数，0 表示不限（持续测距）
     */
    void Init(RadarClient& client, const RadarEventSink& sink, PrintFn print, const RadarRange& range,
              uint32_t scan_limit);

    /**
     * @brief 每控制拍调用一次；非阻塞。
     *
     * 流程：未 READY 时只复位提交标志；READY 且未达扫描次数则请求 SCAN_ONCE；
     * 快照出现新扫描序号时打印距离表，次数用完即结束。
     */
    void Poll();

    /** @brief 本轮是否已达到设定的扫描次数。 */
    bool IsCompleted() const { return (scan_limit_ != 0U) && (scans_done_ >= scan_limit_); }

private:
    /** @brief 把一次障碍结果格式化成坐标 + 距离表。 */
    void PrintTable(const RadarObstacleResult& result) const;

    RadarClient* client_ = nullptr;        /**< 雷达客户端，Init() 注入 */
    const RadarEventSink* sink_ = nullptr; /**< 结果快照，Init() 注入 */
    PrintFn print_ = nullptr;              /**< 输出函数，Init() 注入 */
    RadarRange range_{};                   /**< 探测范围，Init() 注入 */
    uint32_t scan_limit_ = 1U;             /**< 目标扫描次数，0 = 不限 */
    uint32_t scans_done_ = 0U;             /**< 已完成扫描次数 */
    uint32_t last_sequence_ = 0U;          /**< 上次打印的扫描序号，避免重复 */
    bool submitted_ = false;               /**< 本轮是否已提交扫描 */
};

#endif // __RADAR_SCAN_PROBE_HPP
