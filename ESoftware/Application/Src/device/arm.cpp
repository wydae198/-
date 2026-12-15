/**
 * @file    arm.cpp
 * @brief   机械臂的位置控制：目标角插值与到位判定。
 */

#include "device/arm.hpp"

#include <cmath>

#include "app_config.hpp"
#include "bsp_gpio.hpp"
#include "bsp_stepper.hpp"

/**
 * @brief 构造，只保存指针。
 *
 * @param joint 板级关节数组首元素
 * @param limit 板级限位开关数组首元素
 */
Arm::Arm(Stepper* joint, DigitalIn* limit)
    : joint_(joint),
      limit_(limit)
{
}

/**
 * @brief 启动五路关节 PWM 并放开驱动器。
 *
 * @todo 回零不能写在这里。`App_Init()` 是在 `osKernelStart()` 之前调用的，
 *       这里一旦等待限位就会把启动卡死。回零要做成 `Update()` 里的一个状态：
 *       每拍低速朝限位走一点，碰到就把 current_deg_ / target_deg_ 清零再转 Home。
 */
void Arm::Init(void)
{
    for (uint8_t i = 0U; i < kJointCount; ++i)
    {
        joint_[i].Init();
        joint_[i].Enable(true);
    }
}

/**
 * @brief 请求走到某个预设位姿。
 *
 * @param pose 目标位姿
 * @todo PoseTable(pose) 取出五个关节的目标角，写进 target_deg_。
 */
void Arm::Goto(ArmPose pose)
{
    pose_ = pose;
    settled_ = false;
}

/**
 * @brief 直接指定夹爪角度。
 *
 * @param degree 目标角度，度
 */
void Arm::Gripper(float degree)
{
    target_deg_[kJointGripper] = degree;
    settled_ = false;
}

/**
 * @brief 一个控制拍：推进每个关节，然后判断是否全部到位。
 *
 * 先推进再判断，这样「刚好在这一拍走到目标」能立刻被算作到位，
 * 不会拖到下一拍。全部关节进入容差范围才算 settled。
 *
 * @param dt_s 距上一拍的间隔，秒
 */
void Arm::Update(float dt_s)
{
    bool all_reached = true;

    for (uint8_t i = 0U; i < kJointCount; ++i)
    {
        MoveJoint(i, dt_s);

        if (std::fabs(target_deg_[i] - current_deg_[i]) > kJointToleranceDeg)
        {
            all_reached = false;
        }
    }

    settled_ = all_reached;
}

/**
 * @brief 把一个关节朝目标推进一步，并下发转速。
 *
 * @param index 关节下标
 * @param dt_s  距上一拍的间隔，秒
 * @todo 按 kJointSlewDegPerS 把 current_deg_[index] 朝 target_deg_[index]
 *       插值，角度换算成步数交给 Stepper::SetSpeed（或改成按步数下发）。
 */
void Arm::MoveJoint(uint8_t index, float dt_s)
{
    (void)index;
    (void)dt_s;
}

/**
 * @brief 取某个位姿对应的五个关节角度。
 *
 * @param pose 位姿
 * @return 指向 kJointCount 长度角度数组的指针，单位度
 * @todo 每个位姿一行五个角度，单位度。这张表要上台架实测后再填。
 */
const float* Arm::PoseTable(ArmPose pose)
{
    static const float kTable[static_cast<uint8_t>(ArmPose::Count)][kJointCount] = {};
    return kTable[static_cast<uint8_t>(pose)];
}
