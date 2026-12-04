/**
 * @file    odometer.hpp
 * @brief   里程计：对车体速度积分得到位姿。纯算法，无硬件依赖。
 *
 *   x     += (vx * cos(theta) - vy * sin(theta)) * dt
 *   y     += (vx * sin(theta) + vy * cos(theta)) * dt
 *   theta += omega * dt
 *
 * @note 用「车体速度」而不是「每轮速度」积分——麦轮打滑时轮间差异会互相
 *       抵消，不容易积累出虚假旋转。
 * @note IMU 在线时 yaw 更准，由上层决定是否用 IMU 覆盖 theta；本类只做
 *       纯航迹推算，不读任何传感器。
 */

#ifndef __ODOMETER_HPP
#define __ODOMETER_HPP

#include "kinematics.hpp"

/**
 * @brief 场地坐标系下的位姿。
 */
struct Pose
{
    float x = 0.0f;     /**< 横向坐标，mm */
    float y = 0.0f;     /**< 纵向坐标，mm */
    float theta = 0.0f; /**< 航向角，逆时针为正，rad */
};

/**
 * @brief 航迹推算积分器。
 *
 * 无状态依赖、无 I/O，可以在上位机上单独跑单元测试。
 */
class Odometer
{
public:
    /**
     * @brief 用本拍的车体速度推进一拍位姿。
     * @param velocity 本拍的车体速度（通常取指令速度，步进系统里没有实测）
     * @param dt_s     距上一拍的间隔，秒
     */
    void Update(Velocity velocity, float dt_s);

    /** @brief 读取当前位姿。 */
    Pose Get(void) const { return pose_; }

    /** @brief 强制改写位姿，用于回零或重定位。 */
    void Reset(Pose pose) { pose_ = pose; }

private:
    Pose pose_{}; /**< 当前位姿 */
};

#endif // __ODOMETER_HPP
