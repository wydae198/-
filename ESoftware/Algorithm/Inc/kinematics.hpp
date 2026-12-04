/**
 * @file    kinematics.hpp
 * @brief   底盘运动学：车体速度与四轮线速度互转。纯算法，无硬件依赖。
 *
 * 坐标约定（以机器人自身为原点）：
 *   vx    向前为正      mm/s
 *   vy    向左为正      mm/s
 *   omega 逆时针为正    rad/s
 *   轮速  向前为正      mm/s
 *
 * 麦轮逆解（辊子 45°，X 型布置，a 为半轴距、b 为半轮距）：
 *   lf = vx - vy - (a + b) * omega
 *   rf = vx + vy + (a + b) * omega
 *   lb = vx + vy - (a + b) * omega
 *   rb = vx - vy + (a + b) * omega
 *
 * @warning vy 的符号取决于辊子朝向（X 型 / O 型）。装好轮子后必须实测：
 *          发 vy > 0 车往右走的话，把四个式子里的 vy 一起取反即可。
 */

#ifndef __KINEMATICS_HPP
#define __KINEMATICS_HPP

/**
 * @brief 车体速度，机器人自身坐标系。
 */
struct Velocity
{
    float vx = 0.0f;    /**< 前后速度，向前为正，mm/s */
    float vy = 0.0f;    /**< 左右速度，向左为正，mm/s */
    float omega = 0.0f; /**< 旋转角速度，逆时针为正，rad/s */
};

/**
 * @brief 四个轮子的线速度，顺序固定为 左前 / 右前 / 左后 / 右后。
 */
struct WheelSpeed
{
    float lf = 0.0f; /**< 左前，mm/s */
    float rf = 0.0f; /**< 右前，mm/s */
    float lb = 0.0f; /**< 左后，mm/s */
    float rb = 0.0f; /**< 右后，mm/s */
};

/**
 * @brief 麦轮底盘的运动学换算。
 *
 * 无状态、无 I/O，可以在上位机上单独跑单元测试。
 */
class MecanumKinematics
{
public:
    /**
     * @param half_wheelbase 半轴距 a，车体中心到前/后轴的纵向距离，mm
     * @param half_track     半轮距 b，车体中心到左/右轮的横向距离，mm
     */
    constexpr MecanumKinematics(float half_wheelbase, float half_track)
        : half_wheelbase_(half_wheelbase),
          half_track_(half_track)
    {
    }

    /**
     * @brief 车体速度 → 四轮线速度（逆解），控制回路使用。
     * @param velocity 期望的车体速度
     * @return 四个轮子各自应有的线速度，mm/s
     */
    WheelSpeed Inverse(Velocity velocity) const;

    /**
     * @brief 四轮线速度 → 车体速度（正解），里程计使用。
     * @param wheels 四个轮子的实测线速度，mm/s
     * @return 由此反推的车体速度
     */
    Velocity Forward(WheelSpeed wheels) const;

private:
    float half_wheelbase_; /**< a：车体中心到前/后轴的纵向距离，mm */
    float half_track_;     /**< b：车体中心到左/右轮的横向距离，mm */
};

#endif // __KINEMATICS_HPP
