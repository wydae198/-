/**
 * @file    mission/station_map.hpp
 * @brief   站点坐标表：站点名 → 底盘要停靠的场地位姿。
 *
 * 这是“标定数据”的唯一来源。底盘不知道比赛有几个区，StepExecutor 也不知道
 * 每个区在场地哪里；只有这里负责把 Station 翻译成 {x, y, theta}。
 *
 * 之所以单独拆出来：现场调试时改坐标只动这一个文件，不会碰流程代码。
 */

#ifndef __MISSION_STATION_MAP_HPP
#define __MISSION_STATION_MAP_HPP

#include "mission/mission_plan.hpp"
#include "odometer.hpp"

namespace station_map
{
/**
 * @brief 取某个站点机器人应该停靠的位姿。
 *
 * @param station 站点名
 * @return 场地坐标系下的位姿（x/y 单位 mm，theta 单位 rad）
 *
 * @par 需要填写的标定表
 * 当前比赛流程会用到以下站点，每个站点都要现场实测后填表：
 *   - Start    ：抽签确定的启停区（每次比赛可能不同，比赛前要改写/重定位）
 *   - QrBoard  ：二维码板前。注意二维码板位置是随机摆放的，这里只能填一个
 *                “搜索/预备位姿”，到站后还需要视觉定位/对准再读码；
 *                如果你们的方案是视觉直接给目标位姿，可以在 StepExecutor
 *                中单独处理 QrBoard，而不是依赖这张固定表。
 *   - Material ：原料区（转盘前）
 *   - Coarse   ：粗加工区（停靠位）
 *   - Temp     ：暂存区（停靠位）
 * Fine / Product 预留给后续赛项，可先填默认 0。
 *
 * @par 约定
 * - 场地坐标系和 Chassis/Odometer 使用的坐标系必须一致（x 向右、y 向前、
 *   theta 逆时针为正，具体以 odometer.hpp 为准）；
 * - 这张表现在全 0，只保证能编译，绝不代表真实场地坐标；
 * - 不要在这里做运动控制或视觉计算，它只是查表。
 *
 * @todo 骨架阶段当前直接返回默认 Pose{0,0,0}，请先完成实测标定再填表。
 */
Pose PoseFor(Station station);
} // namespace station_map

#endif // __MISSION_STATION_MAP_HPP
