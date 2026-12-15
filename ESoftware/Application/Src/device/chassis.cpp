/**
 * @file    chassis.cpp
 * @brief   底盘的拍内流程：采样 → 反算 → 限速 → 下发 → 积分。
 */

#include "device/chassis.hpp"

#include <cmath>

#include "app_config.hpp"
#include "bsp_encoder.hpp"
#include "bsp_stepper.hpp"

/**
 * @brief 构造，只保存指针和机械尺寸，不碰硬件。
 *
 * @param stepper 板级步进电机数组首元素
 * @param encoder 板级编码器数组首元素
 */
Chassis::Chassis(Stepper* stepper, Encoder* encoder)
    : stepper_(stepper),
      encoder_(encoder),
      kinematics_(kWheelHalfWheelbaseMm, kWheelHalfTrackMm)
{
}

/**
 * @brief 启动四路 PWM 与四路编码器，并放开驱动器。
 */
void Chassis::Init(void)
{
    for (uint8_t i = 0U; i < kWheelCount; ++i)
    {
        stepper_[i].Init();
        stepper_[i].Enable(true);
        encoder_[i].Init();
    }
}

/**
 * @brief 切到速度模式并设定目标速度。
 *
 * @param target 目标速度，mm/s、mm/s、rad/s
 */
void Chassis::SetVelocity(Velocity target)
{
    pose_mode_ = false;
    at_target_ = false;
    target_ = target;
}

/**
 * @brief 切到位置模式并设定目标位姿。
 *
 * @param pose 场地坐标系下的目标位姿
 */
void Chassis::SetTargetPose(Pose pose)
{
    pose_mode_ = true;
    at_target_ = false;
    pose_target_ = pose;
}

/**
 * @brief 运行时改速度上限。
 *
 * @param vel_max_mm_s    线速度上限，mm/s
 * @param omega_max_rad_s 角速度上限，rad/s
 */
void Chassis::SetLimits(float vel_max_mm_s, float omega_max_rad_s)
{
    vel_max_ = vel_max_mm_s;
    omega_max_ = omega_max_rad_s;
}

/**
 * @brief 立即停车。
 *
 * 除了把目标清零，还要清掉失步计数和两种模式的标志——否则下一次启动时
 * 残留的 stalled_ 会让上层误判。
 */
void Chassis::Stop(void)
{
    pose_mode_ = false;
    at_target_ = false;
    target_ = Velocity{};
    applied_ = Velocity{};
    stalled_ = false;
    stall_frames_ = 0U;
    for (uint8_t i = 0U; i < kWheelCount; ++i)
    {
        stepper_[i].Stop();
    }
}

/**
 * @brief 强制改写里程计位姿。
 *
 * @param pose 新的位姿
 */
void Chassis::ResetPose(Pose pose)
{
    odometer_.Reset(pose);
}

/**
 * @brief 一个控制拍。
 *
 * 一拍固定五步，顺序不能换：actual_ 要在里程计之前算好，
 * applied_ 要在下发之前限好。
 *
 * @param dt_s 距上一拍的间隔，秒
 */
void Chassis::Update(float dt_s)
{
    SampleWheels(dt_s);
    UpdateActual();

    if (pose_mode_)
    {
        UpdatePoseMode();
    }

    /* 两种模式最后都要过同一套限速，否则位置模式会一步跳到满速 */
    ApplyLimits(dt_s);

    WriteWheels();
    odometer_.Update(actual_, dt_s);
}

/**
 * @brief 采样四个编码器。
 *
 * @param dt_s 距上一拍的间隔，秒
 */
void Chassis::SampleWheels(float dt_s)
{
    for (uint8_t i = 0U; i < kWheelCount; ++i)
    {
        encoder_[i].Update(dt_s);
    }
}

/**
 * @brief 四个轮速 → 正解 → actual_，并更新失步判定。
 *
 * @todo 四个轮速 → WheelSpeed → kinematics_.Forward() 得到 actual_，
 *       再与 applied_ 比较，连续 kStallFrames 拍低于 kStallSpeedRatio
 *       就置 stalled_。
 */
void Chassis::UpdateActual(void) {}

/**
 * @brief 对目标速度做斜率限制和绝对值限幅。
 *
 * @param dt_s 距上一拍的间隔，秒
 * @todo 对 target_ 的三个轴分别做斜率限制，结果写进 applied_；先按加速度
 *       限制（kChassisAccelMmPerS2 * dt_s），再做绝对值限幅。顺序不要反，
 *       否则限幅后的值还要再被斜坡追一次。
 */
void Chassis::ApplyLimits(float dt_s)
{
    (void)dt_s;
}

/**
 * @brief 位置模式：由位姿误差算出 target_，到位后置 at_target_。
 *
 * @todo 用当前位姿和目标位姿算距离和朝向误差，转换成 target_ 的三个分量；
 *       误差都进了容差就把 at_target_ 置 true 且 target_ 清零。
 */
void Chassis::UpdatePoseMode(void) {}

/**
 * @brief 逆解 applied_ → 四个轮速 → 下发到每个 Stepper。
 *
 * @todo kinematics_.Inverse(applied_) → WheelSpeed → 四个 Stepper::SetSpeed。
 */
void Chassis::WriteWheels(void) {}
