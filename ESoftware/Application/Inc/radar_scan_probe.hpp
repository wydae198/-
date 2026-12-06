/**
 * @file    radar_scan_probe.hpp
 * @brief   一次性扫描探针：仿照例程 demos/demo_scan_once.c 的流程，
 *          READY 后自动提交一次 14 圈坐标扫描，收到障碍结果就打印坐标表。
 *
 * 用途：硬件调试期确认「雷达上报的障碍坐标是否正确」——打印格式与例程
 *       DemoCommon_PrintObstacles 一致，可直接和例程日志 / 主机单测对照。
 *
 * 与例程的差异：例程用回调表收结果，本探针只读 RadarEventSink 的快照，
 * 靠 scan_sequence_ 变化判断「新结果到达」，因此不占用 RadarClient 的
 * 唯一事件注入位（那个位置留给 RadarEventSink，诊断与新鲜度都靠它）。
 *
 * 打印用函数指针注入，本类只依赖 Application 内部类型（R2/R3）：
 * 组合根把 Tool 层的输出函数绑进来，探针不认识 Uart 硬件。
 */

#ifndef __RADAR_SCAN_PROBE_HPP
#define __RADAR_SCAN_PROBE_HPP

#include <cstdint>

#include "radar_client.hpp"
#include "radar_events.hpp"

/**
 * @brief 一次性扫描 + 坐标表输出探针。
 */
class RadarScanProbe
{
public:
    /** @brief 输出一整块文本的函数，由组合根注入（通常是 Tool 层打印函数）。 */
    using PrintFn = void (*)(const char* text);

    /**
     * @brief 绑定客户端、结果快照与输出函数；不启动扫描。
     * @param client 已 Init 的雷达客户端
     * @param sink   同一次装配的事件快照
     * @param print  坐标表输出函数，可为 nullptr（只扫描不打印）
     */
    void Init(RadarClient& client, const RadarEventSink& sink, PrintFn print);

    /**
     * @brief 每控制拍调用一次；非阻塞。
     *
     * 流程：未 READY 时只复位提交标志；READY 且未提交过则请求一次
     * SCAN_ONCE；快照出现新扫描序号时打印坐标表并结束（只扫一次）。
     */
    void Poll();

    /** @brief 本轮是否已拿到结果并打印完毕。 */
    bool IsCompleted() const { return completed_; }

private:
    /** @brief 把一次障碍结果格式化成例程同款坐标表。 */
    void PrintTable(const RadarObstacleResult& result) const;

    RadarClient* client_ = nullptr;        /**< 雷达客户端，Init() 注入 */
    const RadarEventSink* sink_ = nullptr; /**< 结果快照，Init() 注入 */
    PrintFn print_ = nullptr;              /**< 输出函数，Init() 注入 */
    uint32_t last_sequence_ = 0U;          /**< 上次打印的扫描序号，避免重复 */
    bool submitted_ = false;               /**< 本轮是否已提交扫描 */
    bool completed_ = false;               /**< 本轮是否已拿到结果并打印 */
};

#endif // __RADAR_SCAN_PROBE_HPP
