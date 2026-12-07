/**
 * @file    radar_scan_probe.cpp
 * @brief   测距探针实现。流程对齐例程 demo_scan_once.c：
 *          READY → 提交 SCAN_ONCE → 收到结果 → 打印坐标距离表 → 结束。
 */

#include "radar_scan_probe.hpp"

#include <cstdio>

/* 整张表一次性格式化到静态缓冲再交给 Tool 打印，避免逐行 DMA 覆盖。
 * 25 个障碍 × 约 110 字节 + 表头与汇总，3584 够用。 */
static char s_table[3584] = {};

void RadarScanProbe::Init(RadarClient& client, const RadarEventSink& sink, PrintFn print, const RadarRange& range,
                          uint32_t scan_limit)
{
    client_ = &client;
    sink_ = &sink;
    print_ = print;
    range_ = range;
    scan_limit_ = scan_limit;
    scans_done_ = 0U;
    last_sequence_ = 0U;
    submitted_ = false;
}

void RadarScanProbe::Poll()
{
    if ((client_ == nullptr) || (sink_ == nullptr))
    {
        return;
    }

    // 断链后允许重新扫；快照被 RadarClient 清掉，不会误判。
    if (!client_->IsReady())
    {
        submitted_ = false;
        return;
    }

    if (IsCompleted())
    {
        return;
    }

    // 新结果到达：序号变化且快照确实用障碍数据填过。
    const RadarObstacleResult& result = sink_->GetObstacles();
    if (sink_->HasObstacles() && (result.scan_sequence_ != last_sequence_))
    {
        last_sequence_ = result.scan_sequence_;
        ++scans_done_;
        PrintTable(result);
        submitted_ = false; // 次数未用完时，下一拍继续提交
        return;
    }

    // READY 且本轮未提交过：发一次扫描请求。
    if (!submitted_ && (client_->RequestScanOnce() == RadarRequestResult::kAccepted))
    {
        submitted_ = true;
    }
}

void RadarScanProbe::PrintTable(const RadarObstacleResult& result) const
{
    if (print_ == nullptr)
    {
        return;
    }

    int written = 0;
    if (scan_limit_ == 0U)
    {
        written = std::snprintf(s_table, sizeof(s_table),
                                "OBSTACLES sequence=%lu count=%u frames=%u locked=%u overflow=%u\r\n"
                                "  RANGE %lu..%lu mm  scan=%lu/inf\r\n",
                                static_cast<unsigned long>(result.scan_sequence_), result.obstacle_count_,
                                result.frame_count_, result.locked_ ? 1U : 0U, result.overflow_ ? 1U : 0U,
                                static_cast<unsigned long>(range_.min_mm_), static_cast<unsigned long>(range_.max_mm_),
                                static_cast<unsigned long>(scans_done_));
    }
    else
    {
        written = std::snprintf(s_table, sizeof(s_table),
                                "OBSTACLES sequence=%lu count=%u frames=%u locked=%u overflow=%u\r\n"
                                "  RANGE %lu..%lu mm  scan=%lu/%lu\r\n",
                                static_cast<unsigned long>(result.scan_sequence_), result.obstacle_count_,
                                result.frame_count_, result.locked_ ? 1U : 0U, result.overflow_ ? 1U : 0U,
                                static_cast<unsigned long>(range_.min_mm_), static_cast<unsigned long>(range_.max_mm_),
                                static_cast<unsigned long>(scans_done_), static_cast<unsigned long>(scan_limit_));
    }
    if (written < 0)
    {
        return;
    }

    size_t used = static_cast<size_t>(written);
    uint32_t nearest_mm = 0U;    /**< 范围内最近距离 */
    uint8_t in_range_count = 0U; /**< 范围内目标数 */
    bool has_nearest = false;

    for (uint8_t index = 0U; index < result.obstacle_count_; ++index)
    {
        if (used >= sizeof(s_table) - 1U)
        {
            break;
        }

        const RadarObstacle& item = result.obstacles_[index];
        const RadarPolar polar = RadarToPolar(item.x_mm_, item.y_mm_, range_);

        if (polar.in_range_)
        {
            ++in_range_count;
            if (!has_nearest || (polar.distance_mm_ < nearest_mm))
            {
                nearest_mm = polar.distance_mm_;
                has_nearest = true;
            }
        }

        int part = 0;
        if (item.grid_id_ == kRadarGridOutside)
        {
            part =
                std::snprintf(&s_table[used], sizeof(s_table) - used,
                              "  %u: x=%d y=%d dist=%lumm bearing=%+ddeg in=%u grid=outside hits=%u conf=%u pts=%u\r\n",
                              index, item.x_mm_, item.y_mm_, static_cast<unsigned long>(polar.distance_mm_),
                              static_cast<int>(polar.bearing_deg_), polar.in_range_ ? 1U : 0U, item.frame_hits_,
                              item.confidence_percent_, item.point_count_);
        }
        else
        {
            part = std::snprintf(&s_table[used], sizeof(s_table) - used,
                                 "  %u: x=%d y=%d dist=%lumm bearing=%+ddeg in=%u grid=%u hits=%u conf=%u pts=%u\r\n",
                                 index, item.x_mm_, item.y_mm_, static_cast<unsigned long>(polar.distance_mm_),
                                 static_cast<int>(polar.bearing_deg_), polar.in_range_ ? 1U : 0U, item.grid_id_,
                                 item.frame_hits_, item.confidence_percent_, item.point_count_);
        }
        if (part < 0)
        {
            return;
        }
        used += static_cast<size_t>(part);
    }

    if (used < sizeof(s_table) - 1U)
    {
        int part = 0;
        if (has_nearest)
        {
            part = std::snprintf(&s_table[used], sizeof(s_table) - used, "  SUMMARY in_range=%u nearest=%lumm\r\n",
                                 in_range_count, static_cast<unsigned long>(nearest_mm));
        }
        else
        {
            part = std::snprintf(&s_table[used], sizeof(s_table) - used, "  SUMMARY in_range=0 nearest=none\r\n");
        }
        if (part < 0)
        {
            return;
        }
        used += static_cast<size_t>(part);
    }

    print_(s_table);
}
