/**
 * @file    odometer.cpp
 * @brief   航迹推算的实现：一拍一次的位姿积分。
 */

#include "odometer.hpp"

#include <cmath>

/**
 * @brief 用本拍的车体速度推进一拍位姿。
 *
 * 用积分中值：先按本拍转一半的角度把速度旋到场地坐标再平移。
 * 比「用旋转前的角度平移」更接近真实轨迹，代价只有一次 sin/cos。
 *
 * @param velocity 本拍的车体速度
 * @param dt_s     距上一拍的间隔，秒
 */
void Odometer::Update(Velocity velocity, float dt_s)
{
    const float theta_mid = pose_.theta + 0.5f * velocity.omega * dt_s;
    const float cos_theta = std::cos(theta_mid);
    const float sin_theta = std::sin(theta_mid);

    pose_.x += (velocity.vx * cos_theta - velocity.vy * sin_theta) * dt_s;
    pose_.y += (velocity.vx * sin_theta + velocity.vy * cos_theta) * dt_s;
    pose_.theta += velocity.omega * dt_s;
}
