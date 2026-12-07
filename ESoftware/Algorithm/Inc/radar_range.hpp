/**
 * @file    radar_range.hpp
 * @brief   雷达坐标 → 距离 / 方位角换算，以及探测范围判定。
 *
 * 雷达上报的障碍坐标是场地毫米坐标（x 向右、y 向前），但「离我多远」要
 * 自己算：distance = sqrt(x² + y²)。本模块把这件事收在一处，业务和探针都
 * 不再各写一遍平方根，主机单测也能直接验。
 *
 * 只做纯计算，不依赖 HAL / BSP / RTOS（R3）。
 */

#ifndef __RADAR_RANGE_HPP
#define __RADAR_RANGE_HPP

#include <cstdint>

/**
 * @brief 探测范围，闭区间 [min_mm_, max_mm_]，单位 mm。
 *
 * 上下限都参与判定：太近的回波（贴脸杂波）和太远的弱回波都可以排除。
 */
struct RadarRange
{
    uint32_t min_mm_ = 0U;
    uint32_t max_mm_ = 3000U;
};

/** @brief 一个目标相对雷达中心的极坐标。 */
struct RadarPolar
{
    uint32_t distance_mm_ = 0U; /**< 到雷达中心的直线距离，mm，四舍五入。 */
    int16_t bearing_deg_ = 0;   /**< 方位角，度；+Y 方向为 0，+X 方向为 +90，范围 [-180, 180]。 */
    bool in_range_ = false;     /**< 距离是否落在给定范围内。 */
};

/**
 * @brief 障碍到雷达中心的直线距离。
 * @param x_mm 场地 X 坐标，mm
 * @param y_mm 场地 Y 坐标，mm
 * @return 直线距离，mm，四舍五入到整数
 */
uint32_t RadarDistanceMm(int16_t x_mm, int16_t y_mm);

/**
 * @brief 障碍相对雷达 +Y 轴的方位角。
 *
 * 符号约定：右侧（+X）为正、左侧为负，正后方为 ±180。
 *
 * @param x_mm 场地 X 坐标，mm
 * @param y_mm 场地 Y 坐标，mm
 * @return 方位角，度，[-180, 180]；坐标原点返回 0
 */
int16_t RadarBearingDeg(int16_t x_mm, int16_t y_mm);

/**
 * @brief 距离是否落在闭区间内。
 * @param distance_mm 已算好的直线距离，mm
 * @param range       探测范围
 */
bool RadarInRange(uint32_t distance_mm, const RadarRange& range);

/**
 * @brief 一次算完距离、方位角与范围判定，省掉重复开方。
 * @param x_mm 场地 X 坐标，mm
 * @param y_mm 场地 Y 坐标，mm
 * @param range 探测范围
 */
RadarPolar RadarToPolar(int16_t x_mm, int16_t y_mm, const RadarRange& range);

#endif // __RADAR_RANGE_HPP
