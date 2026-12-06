/**
 * @file    radar_scan_probe.cpp
 * @brief   一次性扫描探针实现。流程对齐例程 demo_scan_once.c：
 *          READY → 提交一次 SCAN_ONCE → 收到结果 → 打印坐标表 → 结束。
 */

#include "radar_scan_probe.hpp"

#include <cstdio>

/* 整张表一次性格式化到静态缓冲再交给 Tool 打印，避免逐行 DMA 覆盖。 */
static char s_table[1536] = {};

void RadarScanProbe::Init(RadarClient& client, const RadarEventSink& sink, PrintFn print)
{
    client_ = &client;
    sink_ = &sink;
    print_ = print;
    last_sequence_ = 0U;
    submitted_ = false;
    completed_ = false;
}

void RadarScanProbe::Poll()
{
    if (client_ == nullptr || sink_ == nullptr)
        return;

    // 断链后允许重新扫一次；快照被 RadarClient::drop_link 清掉，不会误判。
    if (!client_->IsReady())
    {
        submitted_ = false;
        return;
    }

    if (completed_)
        return;

    // 新结果到达：序号变化且快照确实用障碍数据填过。
    if (sink_->HasObstacles() && sink_->GetObstacles().scan_sequence_ != last_sequence_)
    {
        last_sequence_ = sink_->GetObstacles().scan_sequence_;
        completed_ = true;
        PrintTable(sink_->GetObstacles());
        return;
    }

    // READY 且本轮未提交过：只发一次扫描请求。
    if (!submitted_ && client_->RequestScanOnce() == RadarRequestResult::kAccepted)
        submitted_ = true;
}

void RadarScanProbe::PrintTable(const RadarObstacleResult& result) const
{
    if (print_ == nullptr)
        return;

    int written =
        std::snprintf(s_table, sizeof(s_table), "OBSTACLES sequence=%lu count=%u frames=%u locked=%u overflow=%u\r\n",
                      static_cast<unsigned long>(result.scan_sequence_), result.obstacle_count_, result.frame_count_,
                      result.locked_ ? 1U : 0U, result.overflow_ ? 1U : 0U);
    if (written < 0)
        return;

    size_t used = static_cast<size_t>(written);
    for (uint8_t index = 0U; index < result.obstacle_count_; ++index)
    {
        const RadarObstacle& item = result.obstacles_[index];
        if (used >= sizeof(s_table) - 1U)
            break;
        int part = 0;
        if (item.grid_id_ == kRadarGridOutside)
        {
            part = std::snprintf(&s_table[used], sizeof(s_table) - used,
                                 "  %u: x=%d y=%d grid=outside hits=%u confidence=%u points=%u\r\n", index, item.x_mm_,
                                 item.y_mm_, item.frame_hits_, item.confidence_percent_, item.point_count_);
        }
        else
        {
            part =
                std::snprintf(&s_table[used], sizeof(s_table) - used,
                              "  %u: x=%d y=%d grid=%u hits=%u confidence=%u points=%u\r\n", index, item.x_mm_,
                              item.y_mm_, item.grid_id_, item.frame_hits_, item.confidence_percent_, item.point_count_);
        }
        if (part < 0)
            return;
        used += static_cast<size_t>(part);
    }

    print_(s_table);
}
