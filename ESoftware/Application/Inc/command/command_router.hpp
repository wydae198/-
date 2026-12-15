/**
 * @file    command/command_router.hpp
 * @brief   上位机命令：串口收到的一帧 = 一个命令字 + 若干 float 参数。
 *
 * 这里只做「解析 + 分发」，不含任何业务逻辑。调车时用它在线改目标、
 * 测关节、改限速，避免每改一个数值就重新烧一次固件。
 *
 * 帧格式（全部小端，紧跟 Uart 帧的第一个字节）：
 * @code
 *   0x01 SetVelocity   3 float : vx(mm/s) vy(mm/s) omega(rad/s)
 *   0x02 SetPose       3 float : x(mm) y(mm) theta(rad)
 *   0x03 Stop          无
 *   0x04 StartMission  无（按视觉已读到的任务码）
 *   0x05 SetArmPose    1 float : ArmPose 序号
 *   0x06 SetGripper    1 float : 角度
 *   0x07 ResetPose     2 float : x(mm) y(mm)
 *   0x08 SetLimits     2 float : 最大线速度 最大角速度
 * @endcode
 *
 * @note 参数个数由帧长自动推断（`(len - 1) / 4`），最多取 3 个，所以少发
 *       参数不会越界，多发的会被忽略。
 */

#ifndef __COMMAND_ROUTER_HPP
#define __COMMAND_ROUTER_HPP

#include <cstdint>

#include "bsp_uart.hpp"
#include "device/arm.hpp"
#include "device/chassis.hpp"
#include "mission/mission.hpp"

/**
 * @brief 命令字。
 */
enum class CommandId : uint8_t
{
    SetVelocity = 0x01U,  /**< 速度模式：直接给定车体速度 */
    SetPose = 0x02U,      /**< 位置模式：给定目标位姿 */
    Stop = 0x03U,         /**< 立即停车 */
    StartMission = 0x04U, /**< 开始执行任务 */
    SetArmPose = 0x05U,   /**< 机械臂走到预设位姿 */
    SetGripper = 0x06U,   /**< 直接给定夹爪角度 */
    ResetPose = 0x07U,    /**< 改写里程计位姿 */
    SetLimits = 0x08U,    /**< 改速度上限 */
};

/**
 * @brief 解析后的一条命令。
 */
struct Command
{
    CommandId type = CommandId::Stop; /**< 命令字 */
    float arg[3] = {};        /**< 参数，未用到的位置保持 0 */
};

/**
 * @brief 命令队列的消费者：解析并分发到 Chassis / Arm / Mission。
 */
class CommandRouter
{
public:
    /**
     * @param chassis 底盘
     * @param arm     机械臂
     * @param mission 任务状态机
     */
    CommandRouter(Chassis& chassis, Arm& arm, Mission& mission);

    /**
     * @brief 绑定命令队列。
     * @param rx_queue 由 `App_Init()` 创建，元素类型必须是 `Uart::Frame`
     */
    void Init(osMessageQueueId_t rx_queue);

    /**
     * @brief 把命令队列抽干并逐条执行。
     * @note 每拍调用一次，一次抽干，保证同一拍内的多条命令按到达顺序生效。
     */
    void Poll(void);

private:
    /**
     * @brief 一帧 → 一条命令。
     * @param frame   原始帧
     * @param command 输出
     * @return 帧长不足 1 字节返回 false
     */
    static bool Parse(const Uart::Frame& frame, Command& command);

    /**
     * @brief 执行一条命令。
     * @param command 已解析的命令
     */
    void Apply(const Command& command);

    Chassis& chassis_; /**< 底盘 */
    Arm& arm_;         /**< 机械臂 */
    Mission& mission_; /**< 任务状态机 */

    osMessageQueueId_t rx_queue_ = nullptr; /**< 命令队列，元素为 Uart::Frame */
};

#endif // __COMMAND_ROUTER_HPP
