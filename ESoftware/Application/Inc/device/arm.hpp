/**
 * @file    arm.hpp
 * @brief   机械臂：四个关节 + 一个夹爪，每个关节一个步进电机和一个限位开关。
 *
 * 步进没有编码器，出厂时靠限位开关回零确定零点，之后靠步数计数知道位置。
 * 所以位置控制是「开环 + 回零」，不是闭环。
 */

#ifndef __DEVICE_ARM_HPP
#define __DEVICE_ARM_HPP

#include <cstdint>

#include "board_config.hpp"

class Stepper;  /**< BSP 步进驱动，定义在 bsp_stepper.hpp */
class DigitalIn; /**< BSP 限位开关，定义在 bsp_gpio.hpp */

/** 底座回转关节的下标。 */
constexpr uint8_t kJointBase = 0U;

/** 大臂关节的下标。 */
constexpr uint8_t kJointShoulder = 1U;

/** 小臂关节的下标。 */
constexpr uint8_t kJointElbow = 2U;

/** 腕关节的下标。 */
constexpr uint8_t kJointWrist = 3U;

/** 夹爪的下标。它不是位姿的一部分，可以单独用 `Gripper()` 控制。 */
constexpr uint8_t kJointGripper = 4U;

/**
 * @brief 比赛中会用到的固定位姿。
 *
 * 新增动作时先在这里加一项，再去 `Arm::PoseTable()` 补一行实测角度。
 */
enum class ArmPose : uint8_t
{
    Home = 0U,    /**< 收藏位，所有关节回零 */
    Travel,       /**< 收起来跑路，重心低、不挡视觉 */
    PickFloor,    /**< 抓地面物料 */
    PickLow,      /**< 抓暂存区物料 */
    PickHigh,     /**< 抓粗加工区物料 */
    PlaceRing,    /**< 放到色环上 */
    PlaceCoarse,  /**< 放粗加工区 */
    PlaceProduct, /**< 放成品区 */
    PlaceStack,   /**< 暂存区第二批物料码垛到第一批物料上 */
    Count,        /**< 哨兵，不是合法位姿 */
};

/**
 * @brief 五轴机械臂的位置控制器。
 *
 * 只做「把每个关节朝目标角度推进一步」这一件事，一个控制拍调一次
 * `Update()`。位置是软件推算出来的，不是测出来的。
 */
class Arm
{
public:
    /**
     * @param joint 板级关节数组首元素，长度必须等于 kJointCount
     * @param limit 板级限位开关数组首元素，索引与 joint 一一对应
     */
    Arm(Stepper* joint, DigitalIn* limit);

    /**
     * @brief 启动五路关节 PWM 并放开驱动器。
     * @note 回零不能写在这里：`App_Init()` 在 `osKernelStart()` 之前跑，
     *       一旦在这里等限位就会把启动卡死。回零要做成 `Update()` 里的一个状态。
     */
    void Init(void);

    /**
     * @brief 一个控制拍：把当前角度朝目标角度插值，再下发。
     * @param dt_s 距上一拍的间隔，秒
     */
    void Update(float dt_s);

    /**
     * @brief 请求走到某个预设位姿。
     * @param pose 目标位姿
     * @note 只修改目标，真正的运动由后续的 `Update()` 一拍一拍推进。
     */
    void Goto(ArmPose pose);

    /**
     * @brief 直接指定夹爪角度，绕过位姿表。
     * @param degree 目标角度，度
     * @note 下一次 `Goto()` 会把夹爪重新设成位姿表里的值。
     */
    void Gripper(float degree);

    /** @brief 五个关节是否全部到达各自目标。 */
    bool IsSettled(void) const { return settled_; }

    /** @brief 最近一次 `Goto()` 请求的位姿，不是实测位姿（步进没有编码器）。 */
    ArmPose GetTargetPose(void) const { return pose_; }

private:
    /**
     * @brief 把一个关节朝目标推进一步，并下发转速。
     * @param index 关节下标，见 kJoint* 常量
     * @param dt_s  距上一拍的间隔，秒
     */
    void MoveJoint(uint8_t index, float dt_s);

    /**
     * @brief 取某个位姿对应的五个关节角度。
     * @param pose 位姿
     * @return 指向 kJointCount 长度角度数组的指针，单位度
     */
    static const float* PoseTable(ArmPose pose);

    Stepper* joint_;   /**< 板级关节数组首元素 */
    DigitalIn* limit_; /**< 板级限位数组首元素 */

    float target_deg_[kJointCount] = {};  /**< 各关节目标角度，度 */
    float current_deg_[kJointCount] = {}; /**< 各关节推算的当前角度，度 */
    ArmPose pose_ = ArmPose::Home;        /**< 最近一次请求的位姿 */
    bool settled_ = true;                 /**< 是否全部到位 */
};

#endif // __DEVICE_ARM_HPP
