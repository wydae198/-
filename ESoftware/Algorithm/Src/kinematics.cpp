/**
 * @file    kinematics.cpp
 * @brief   麦轮运动学的两种换算。
 */

#include "kinematics.hpp"

/** 四轮求和后取平均的系数 1/4，提成常量省掉每拍一次除法。 */
constexpr float kQuarter = 0.25f;

/**
 * @brief 车体速度 → 四轮线速度。
 *
 * 平移分量四轮同号，自转分量按对角线反号，两者按轮位置叠加。
 * 自转分量 (a + b) * omega 四个轮子共用，只算一次。
 *
 * @param velocity 期望的车体速度
 * @return 四个轮子各自应有的线速度，mm/s
 */
WheelSpeed MecanumKinematics::Inverse(Velocity velocity) const
{
    const float spin = (half_wheelbase_ + half_track_) * velocity.omega;

    WheelSpeed wheels;
    wheels.lf = velocity.vx - velocity.vy - spin;
    wheels.rf = velocity.vx + velocity.vy + spin;
    wheels.lb = velocity.vx + velocity.vy - spin;
    wheels.rb = velocity.vx - velocity.vy + spin;
    return wheels;
}

/**
 * @brief 四轮线速度 → 车体速度。
 *
 * 是 Inverse 的逆运算：vx 四轮相加，vy 左右相消，omega 对角相消。
 * 分母 4 * (a + b) 来自自转分量在每个轮子上都贡献 ±(a + b) * omega。
 *
 * @param wheels 四个轮子的实测线速度，mm/s
 * @return 由此反推的车体速度
 */
Velocity MecanumKinematics::Forward(WheelSpeed wheels) const
{
    const float turn = half_wheelbase_ + half_track_;

    Velocity velocity;
    velocity.vx = (wheels.lf + wheels.rf + wheels.lb + wheels.rb) * kQuarter;
    velocity.vy = (-wheels.lf + wheels.rf + wheels.lb - wheels.rb) * kQuarter;
    velocity.omega = (-wheels.lf + wheels.rf - wheels.lb + wheels.rb) / (4.0f * turn);
    return velocity;
}
