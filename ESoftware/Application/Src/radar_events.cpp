/**
 * @file    radar_events.cpp
 * @brief   雷达事件快照的落地实现。
 */

#include "radar_events.hpp"

/**
 * @brief 清空快照并重置时间基准。
 *
 * @param now_ms 初始化时刻，必须与后续 IsFresh() 的 now_ms 同源
 * @param now_fn 事件回调里取 tick 的函数
 */
void RadarEventSink::Init(uint32_t now_ms, NowFn now_fn)
{
    obstacles_ = RadarObstacleResult{};
    grid_ = RadarGridResult{};
    last_error_ = RadarError{};

    now_fn_ = now_fn;
    obstacle_time_ms_ = now_ms;
    grid_time_ms_ = now_ms;
    hello_count_ = 0U;
    error_count_ = 0U;
    has_obstacles_ = false;
}

/**
 * @brief 最近一次障碍结果是否新鲜。
 *
 * 用无符号差值而非强转 int32：只要 max_age_ms 远小于 2^32，tick 回绕仍正确。
 * 没收到过结果一律判过期。
 *
 * @param now_ms     当前 tick
 * @param max_age_ms 有效期，毫秒
 */
bool RadarEventSink::IsFresh(uint32_t now_ms, uint32_t max_age_ms) const
{
    return has_obstacles_ && ((now_ms - obstacle_time_ms_) < max_age_ms);
}

/**
 * @brief 障碍结果的年龄。
 */
uint32_t RadarEventSink::GetAgeMs(uint32_t now_ms) const
{
    return has_obstacles_ ? (now_ms - obstacle_time_ms_) : UINT32_MAX;
}

/**
 * @brief HELLO：只计数，握手状态由 RadarClient::GetState() 负责。
 */
void RadarEventSink::OnHello(const RadarHello& data)
{
    (void)data;
    ++hello_count_;
}

/**
 * @brief 状态事件：本快照不存，避免与 RadarClient 的状态两份真相。
 */
void RadarEventSink::OnState(const RadarState& data)
{
    (void)data;
}

/**
 * @brief Flash 状态事件：由校准流程用，当前任务流程不消费。
 */
void RadarEventSink::OnPersisted(const RadarPersistedState& data)
{
    (void)data;
}

/**
 * @brief 障碍结果：整份复制并打时间戳。
 */
void RadarEventSink::OnObstacles(const RadarObstacleResult& data)
{
    obstacles_ = data;
    obstacle_time_ms_ = (now_fn_ != nullptr) ? now_fn_() : obstacle_time_ms_;
    has_obstacles_ = true;
}

/**
 * @brief 方格结果：整份复制，供建图流程使用。
 */
void RadarEventSink::OnGrid(const RadarGridResult& data)
{
    grid_ = data;
    grid_time_ms_ = (now_fn_ != nullptr) ? now_fn_() : grid_time_ms_;
}

/**
 * @brief 点云事件：数据量较大，本次接入只过路不存。
 */
void RadarEventSink::OnPointCloud(const RadarPointCloud& data)
{
    (void)data;
}

/**
 * @brief 统计事件：暂不存，需要时可在此加计数器。
 */
void RadarEventSink::OnStats(const RadarStats& data)
{
    (void)data;
}

/**
 * @brief 校准结果：暂不存。
 */
void RadarEventSink::OnCalibration(const RadarCalibration& data)
{
    (void)data;
}

/**
 * @brief 路径结果：本队走自建 A*，雷达 Flash 路径只作参考。
 */
void RadarEventSink::OnPath(const RadarPathResult& data)
{
    (void)data;
}

/**
 * @brief 错误：覆盖最近一次并累加计数。
 */
void RadarEventSink::OnError(const RadarError& data)
{
    last_error_ = data;
    ++error_count_;
}
