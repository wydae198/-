/**
 * @file    command/command_router.cpp
 * @brief   上位机命令的解析与分发。
 */

#include "command/command_router.hpp"

#include <cstring>

/**
 * @brief 构造，只保存三个引用。
 *
 * @param chassis 底盘
 * @param arm     机械臂
 * @param mission 任务状态机
 */
CommandRouter::CommandRouter(Chassis& chassis, Arm& arm, Mission& mission)
    : chassis_(chassis),
      arm_(arm),
      mission_(mission)
{
}

/**
 * @brief 绑定命令队列。
 *
 * @param rx_queue 由 `App_Init()` 创建，元素类型必须是 `Uart::Frame`
 */
void CommandRouter::Init(osMessageQueueId_t rx_queue)
{
    rx_queue_ = rx_queue;
}

/**
 * @brief 把命令队列抽干并逐条执行。
 */
void CommandRouter::Poll(void)
{
    Uart::Frame frame;
    Command command;

    while (osMessageQueueGet(rx_queue_, &frame, nullptr, 0U) == osOK)
    {
        if (Parse(frame, command))
        {
            Apply(command);
        }
    }
}

/**
 * @brief 一帧 → 一条命令。
 *
 * 参数个数由命令字决定，帧长必须正好匹配——不匹配说明发错了或者是噪声，
 * 整帧丢弃。这样协议表写在代码里，而不是靠「帧有多长就收几个参数」去猜。
 *
 * @param frame   原始帧
 * @param command 输出
 * @return 帧非法或命令字未知时返回 false
 */
bool CommandRouter::Parse(const Uart::Frame& frame, Command& command)
{
    if (frame.len < 1U)
    {
        return false;
    }

    command = Command{}; /* 整条先归零，后面只填本帧真正带来的字段 */
    command.type = static_cast<CommandId>(frame.data[0]);

    uint8_t count = 0U;
    switch (command.type)
    {
    case CommandId::SetVelocity:
    case CommandId::SetPose:
        count = 3U;
        break;

    case CommandId::SetArmPose:
    case CommandId::SetGripper:
        count = 1U;
        break;

    case CommandId::ResetPose:
    case CommandId::SetLimits:
        count = 2U;
        break;

    case CommandId::Stop:
    case CommandId::StartMission:
        count = 0U;
        break;

    default:
        return false; /* 未知命令字，丢弃 */
    }

    const uint8_t* payload = &frame.data[1];

    if ((frame.len - 1U) != (count * 4U))
    {
        return false; /* 参数个数与命令字不符，丢弃 */
    }

    for (uint8_t i = 0U; i < count; ++i)
    {
        std::memcpy(&command.arg[i], &payload[i * 4U], sizeof(float));
    }

    return true;
}

/**
 * @brief 执行一条命令。
 *
 * @param command 已解析的命令
 */
void CommandRouter::Apply(const Command& command)
{
    switch (command.type)
    {
    case CommandId::SetVelocity:
        chassis_.SetVelocity(Velocity{command.arg[0], command.arg[1], command.arg[2]});
        break;

    case CommandId::SetPose:
        chassis_.SetTargetPose(Pose{command.arg[0], command.arg[1], command.arg[2]});
        break;

    case CommandId::Stop:
        chassis_.Stop();
        break;

    case CommandId::StartMission:
        mission_.Start();
        break;

    case CommandId::SetArmPose:
        /* 先检查范围再转换：NaN、负数或越界值直接丢弃，
         * 否则 PoseTable 会按越界下标取表，属于未定义行为。 */
        if (command.arg[0] >= 0.0f &&
            command.arg[0] < static_cast<float>(ArmPose::Count))
        {
            arm_.Goto(static_cast<ArmPose>(static_cast<uint8_t>(command.arg[0])));
        }
        break;

    case CommandId::SetGripper:
        arm_.Gripper(command.arg[0]);
        break;

    case CommandId::ResetPose:
        chassis_.ResetPose(Pose{command.arg[0], command.arg[1], 0.0f});
        break;

    case CommandId::SetLimits:
        chassis_.SetLimits(command.arg[0], command.arg[1]);
        break;
    }
}
