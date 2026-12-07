/**
 * @file    radar_range.cpp
 * @brief   距离 / 方位角换算实现。用 float 计算、整数返回：
 *          毫米级精度下 float 的尾数足够，且不必引入定点库。
 */

#include "radar_range.hpp"

#include <cmath>

namespace
{
/** 弧度 → 度。 */
constexpr float kDegPerRad = 57.29577951f;
} // namespace

uint32_t RadarDistanceMm(int16_t x_mm, int16_t y_mm)
{
    const float x = static_cast<float>(x_mm);
    const float y = static_cast<float>(y_mm);
    const float distance = std::sqrt((x * x) + (y * y));

    // +0.5f 做四舍五入：379.47 mm 报 379，379.51 mm 报 380。
    return static_cast<uint32_t>(distance + 0.5f);
}

int16_t RadarBearingDeg(int16_t x_mm, int16_t y_mm)
{
    // atan2(0, 0) 无定义，原点直接给 0。
    if ((x_mm == 0) && (y_mm == 0))
    {
        return 0;
    }

    const float angle = std::atan2(static_cast<float>(x_mm), static_cast<float>(y_mm)) * kDegPerRad;
    const float rounded = (angle >= 0.0f) ? (angle + 0.5f) : (angle - 0.5f);

    int32_t degree = static_cast<int32_t>(rounded);
    if (degree > 180)
    {
        degree = 180;
    }
    if (degree < -180)
    {
        degree = -180;
    }

    return static_cast<int16_t>(degree);
}

bool RadarInRange(uint32_t distance_mm, const RadarRange& range)
{
    return (distance_mm >= range.min_mm_) && (distance_mm <= range.max_mm_);
}

RadarPolar RadarToPolar(int16_t x_mm, int16_t y_mm, const RadarRange& range)
{
    RadarPolar polar;
    polar.distance_mm_ = RadarDistanceMm(x_mm, y_mm);
    polar.bearing_deg_ = RadarBearingDeg(x_mm, y_mm);
    polar.in_range_ = RadarInRange(polar.distance_mm_, range);
    return polar;
}
