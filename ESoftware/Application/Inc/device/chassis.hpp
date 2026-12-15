/**
 * @file    chassis.hpp
 * @brief   底盘：四个步进轮 + 四个编码器，对外只暴露「车体速度」这一个概念。
 *
 * 上层说「往前 300、往左 0、转 0.5」，这里负责换算成四个轮子各自该转多快。
 *
 * @note 步进是开环调速：算出轮速直接下发，不跑速度 PID。编码器只做两件事——
 *       算里程计，以及比对指令速度判断是否失步 / 堵转。
 */

#ifndef __DEVICE_CHASSIS_HPP
#define __DEVICE_CHASSIS_HPP

#include <cstdint>

#include "app_config.hpp"
#include "board_config.hpp"
#include "kinematics.hpp"
#include "odometer.hpp"

class Stepper; /**< BSP 步进驱动，定义在 bsp_stepper.hpp */
class Encoder; /**< BSP 编码器，定义在 bsp_encoder.hpp */

/**
 * @brief 麦轮底盘的统一接口。
 *
 * 两种工作模式，由最后调用的那个设置函数决定：
 *   - 速度模式：`SetVelocity()`，直接按给定的车体速度跑；
 *   - 位置模式：`SetTargetPose()`，自己算怎么走过去，到位后 `IsAtTarget()` 置真。
 *
 * 每拍调用一次 `Update()`，内部把「采样 → 反算 → 限速 → 下发 → 积分」串起来。
 */
class Chassis
{
public:
    /**
     * @param stepper 板级步进电机数组首元素，长度必须等于 kWheelCount
     * @param encoder 板级编码器数组首元素，索引与 stepper 一一对应
     */
    Chassis(Stepper* stepper, Encoder* encoder);

    /** @brief 启动四路 PWM 与四路编码器，并放开驱动器。 */
    void Init(void);

    /**
     * @brief 一个控制拍。
     *
     * 顺序固定为：采样编码器 → 反算车体速度 → （位置模式）算速度指令 →
     * 斜率限制 → 下发四轮 → 里程计积分。顺序不能换。
     *
     * @param dt_s 距上一拍的间隔，秒
     */
    void Update(float dt_s);

    /**
     * @brief 速度模式：直接给定车体目标速度。
     * @param target 目标速度，mm/s、mm/s、rad/s
     * @note 会切回速度模式并清除「已到位」标志。
     */
    void SetVelocity(Velocity target);

    /** @brief 立即停车，同时清掉失步计数和两种模式的标志。 */
    void Stop(void);

    /**
     * @brief 位置模式：给定目标位姿，底盘自己走过去。
     * @param pose 场地坐标系下的目标位姿
     * @note 再调 `SetVelocity()` 会切回速度模式。
     */
    void SetTargetPose(Pose pose);

    /** @brief 位置模式下是否已经到达目标位姿。 */
    bool IsAtTarget(void) const { return at_target_; }

    /**
     * @brief 运行时改速度上限，调车时不用重新编译。
     * @param vel_max_mm_s     线速度上限，mm/s
     * @param omega_max_rad_s  角速度上限，rad/s
     */
    void SetLimits(float vel_max_mm_s, float omega_max_rad_s);

    /** @brief 上层要求的目标速度。 */
    Velocity GetTarget(void) const { return target_; }

    /** @brief 编码器测得的实际速度。 */
    Velocity GetActual(void) const { return actual_; }

    /** @brief 里程计推算出的当前位姿。 */
    Pose GetPose(void) const { return odometer_.Get(); }

    /**
     * @brief 强制改写里程计位姿。
     * @param pose 新的位姿
     */
    void ResetPose(Pose pose);

    /**
     * @brief 是否检测到失步或堵转。
     * @return 指令速度明显大于实际速度且持续多拍时返回 true
     */
    bool IsStalled(void) const { return stalled_; }

private:
    /**
     * @brief 采样四个编码器，刷新各自的转速。
     * @param dt_s 距上一拍的间隔，秒
     */
    void SampleWheels(float dt_s);

    /** @brief 四个轮速 → 正解 → actual_，并更新失步判定。 */
    void UpdateActual(void);

    /**
     * @brief 对目标速度做斜率限制和绝对值限幅，结果写进 applied_。
     * @param dt_s 距上一拍的间隔，秒
     */
    void ApplyLimits(float dt_s);

    /** @brief 位置模式：由位姿误差算出 target_，到位后置 at_target_。 */
    void UpdatePoseMode(void);

    /** @brief 逆解 applied_ → 四个轮速 → 下发到每个 Stepper。 */
    void WriteWheels(void);

    Stepper* stepper_; /**< 指向板级数组首元素，长度恒为 kWheelCount */
    Encoder* encoder_; /**< 指向板级数组首元素，索引与 stepper_ 对应 */

    MecanumKinematics kinematics_; /**< 车体速度与轮速的换算 */
    Odometer odometer_;            /**< 位姿积分器 */

    Velocity target_{};  /**< 上层要的 */
    Velocity applied_{}; /**< 斜率限制后，真正下发的 */
    Velocity actual_{};  /**< 编码器测得的 */

    Pose pose_target_{};     /**< 位置模式的目标位姿 */
    bool pose_mode_ = false; /**< true 为位置模式，false 为速度模式 */
    bool at_target_ = false; /**< 位置模式是否已到位 */

    float vel_max_ = kChassisVelMaxMmPerS;      /**< 线速度上限，mm/s */
    float omega_max_ = kChassisOmegaMaxRadPerS; /**< 角速度上限，rad/s */

    uint32_t stall_frames_ = 0U; /**< 连续跟不上的拍数 */
    bool stalled_ = false;       /**< 失步 / 堵转标志 */
};

#endif // __DEVICE_CHASSIS_HPP
