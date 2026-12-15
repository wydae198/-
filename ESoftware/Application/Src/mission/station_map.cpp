/**
 * @file    station_map.cpp
 * @brief   站点坐标表（骨架：当前全部返回默认位姿，等待实测标定）。
 */

#include "mission/station_map.hpp"

namespace station_map
{
/**
 * @brief 取某个站点机器人应该停靠的位姿。
 *
 * @param station 站点名
 * @return 场地坐标系下的位姿，单位 mm / rad
 *
 * @todo 当前是骨架占位，直接返回 Pose{}（全 0）。
 *
 * 实现方式可以参照旧的 ZonePose：用一张按 Station 下标索引的静态表，
 * 每个站点一行 {x, y, theta}，例如：
 *   static const Pose kTable[static_cast<uint8_t>(Station::Count)] = {
 *       {  0.0f,   0.0f, 0.0f},  // Start，比赛前按抽签结果重定位
 *       {  0.0f, 500.0f, 0.0f},  // QrBoard，仅为搜索起点，需视觉修正
 *       ...
 *   };
 * 表里的数值必须到比赛场地上实测；没有实测前不要填看起来合理的假数。
 */
Pose PoseFor(Station station)
{
    (void)station;
    return Pose{};
}
} // namespace station_map
