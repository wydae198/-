/**
 * @file    radar_events.hpp
 * @brief   雷达事件的落地接收方：存最近一次结果 + 采集时刻 + 错误计数。
 *
 * 组合根把本对象注入 RadarClient，事件都在 RadarClient::Poll() 所在任务
 * 上下文执行，所以成员不需要加锁。
 *
 * 新鲜度由本对象判定：8 s 是事务超时，不是结果有效期（例程 H3）。业务侧
 * 用 IsFresh() 决定能否用这份结果，过期就降速或停车，不要只看 result 非空。
 *
 * @note 本类不认识 Mission / Chassis，只提供只读快照；谁用这份数据由组合根
 *       决定，避免 Application 同层横向依赖（R2）。
 */

#ifndef __RADAR_EVENTS_HPP
#define __RADAR_EVENTS_HPP

#include <cstdint>

#include "iradar_events.hpp"
#include "radar_types.hpp"

/**
 * @brief 雷达事件快照与新鲜度闸门。
 */
class RadarEventSink : public IRadarEvents
{
public:
    /** @brief 取当前毫秒 tick 的函数，由组合根注入，与 IRadarPort 同源。 */
    using NowFn = uint32_t (*)(void);

    /**
     * @brief 清空快照，注入时钟源。
     * @param now_ms 初始化时刻
     * @param now_fn 取 tick 的函数；事件回调里用它给结果打时间戳
     */
    void Init(uint32_t now_ms, NowFn now_fn);

    /**
     * @brief 最近一次障碍结果是否在有效期内。
     * @param now_ms     当前 tick
     * @param max_age_ms 结果有效期，毫秒
     */
    bool IsFresh(uint32_t now_ms, uint32_t max_age_ms) const;

    /** @brief 最近一次障碍结果的年龄，毫秒；无符号差值，回绕安全。 */
    uint32_t GetAgeMs(uint32_t now_ms) const;

    /** @brief 是否收到过障碍结果；探针用它区分「空结果」与「还没收到」。 */
    bool HasObstacles(void) const { return has_obstacles_; }

    /** @brief 最近一次障碍结果，未收到时 obstacle_count_ = 0。 */
    const RadarObstacleResult& GetObstacles(void) const { return obstacles_; }

    /** @brief 最近一次方格结果。 */
    const RadarGridResult& GetGrid(void) const { return grid_; }

    /** @brief 最近一次错误。 */
    RadarError GetLastError(void) const { return last_error_; }

    /** @brief 累计错误数。 */
    uint16_t GetErrorCount(void) const { return error_count_; }

    /** @brief 累计 HELLO 个数，用于调试握手是否持续。 */
    uint32_t GetHelloCount(void) const { return hello_count_; }

    /* ---- IRadarEvents ---- */

    void OnHello(const RadarHello& data) override;
    void OnState(const RadarState& data) override;
    void OnPersisted(const RadarPersistedState& data) override;
    void OnObstacles(const RadarObstacleResult& data) override;
    void OnGrid(const RadarGridResult& data) override;
    void OnPointCloud(const RadarPointCloud& data) override;
    void OnStats(const RadarStats& data) override;
    void OnCalibration(const RadarCalibration& data) override;
    void OnPath(const RadarPathResult& data) override;
    void OnError(const RadarError& data) override;

private:
    RadarObstacleResult obstacles_{}; /**< 最近一次障碍坐标结果 */
    RadarGridResult grid_{};          /**< 最近一次方格结果 */
    RadarError last_error_{};         /**< 最近一次错误 */

    uint32_t obstacle_time_ms_ = 0U; /**< 障碍结果采集时刻 */
    uint32_t grid_time_ms_ = 0U;     /**< 方格结果采集时刻 */

    NowFn now_fn_ = nullptr;     /**< 时钟源，Init() 注入 */
    uint32_t hello_count_ = 0U;  /**< 累计 HELLO 数 */
    uint16_t error_count_ = 0U;  /**< 累计错误数 */
    bool has_obstacles_ = false; /**< 是否收到过障碍结果 */
};

#endif // __RADAR_EVENTS_HPP
