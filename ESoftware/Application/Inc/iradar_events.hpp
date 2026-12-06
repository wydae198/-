/**
 * @file    iradar_events.hpp
 * @brief   雷达事件接收接口——回调接收方只依赖本接口，不 include radar_client.hpp。
 *
 * 与 IChassis / ILift / IVision 同一套路：由 app_runtime.cpp 把具体实现注入
 * RadarClient 构造函数（R2 同层不横向）。所有回调都在 RadarClient::Poll()
 * 所在任务执行，回调内不要延时或再次 Poll。
 */

#ifndef __IRADAR_EVENTS_HPP
#define __IRADAR_EVENTS_HPP

#include "radar_types.hpp"

class IRadarEvents
{
public:
    virtual ~IRadarEvents() = default;

    /** 握手及健康探测。 */
    virtual void OnHello(const RadarHello& data) = 0;
    /** 链路 / 事务状态变化。 */
    virtual void OnState(const RadarState& data) = 0;
    /** Flash 保存状态。 */
    virtual void OnPersisted(const RadarPersistedState& data) = 0;
    /** 完整障碍坐标结果。 */
    virtual void OnObstacles(const RadarObstacleResult& data) = 0;
    /** 障碍方格结果。 */
    virtual void OnGrid(const RadarGridResult& data) = 0;
    /** 完整显示点云。 */
    virtual void OnPointCloud(const RadarPointCloud& data) = 0;
    /** 点云统计。 */
    virtual void OnStats(const RadarStats& data) = 0;
    /** 校准结果。 */
    virtual void OnCalibration(const RadarCalibration& data) = 0;
    /** 路径拐点 / 终点。 */
    virtual void OnPath(const RadarPathResult& data) = 0;
    /** 本地或雷达错误。 */
    virtual void OnError(const RadarError& data) = 0;
};

/** 空实现，便于只关心部分事件的接收方继承，不必重写全部十个方法。 */
class RadarEventsNull : public IRadarEvents
{
public:
    void OnHello(const RadarHello&) override {}
    void OnState(const RadarState&) override {}
    void OnPersisted(const RadarPersistedState&) override {}
    void OnObstacles(const RadarObstacleResult&) override {}
    void OnGrid(const RadarGridResult&) override {}
    void OnPointCloud(const RadarPointCloud&) override {}
    void OnStats(const RadarStats&) override {}
    void OnCalibration(const RadarCalibration&) override {}
    void OnPath(const RadarPathResult&) override {}
    void OnError(const RadarError&) override {}
};

#endif // __IRADAR_EVENTS_HPP
