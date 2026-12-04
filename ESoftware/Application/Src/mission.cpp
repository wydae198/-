/**
 * @file    mission.cpp
 * @brief   任务状态机：按计划表在分区之间移动，并在每个分区执行一次动作。
 *
 * 核心约定：`Update()` 只负责「判断该不该换状态」，所有下发动作都放在
 * `Enter()` 里做一次。两者分开以后，就不会出现「每一拍都重新下发同一目标」
 * 这种隐蔽的重复动作。
 */

#include "mission.hpp"

/**
 * @brief 构造，只保存三个引用。
 *
 * @param chassis 底盘
 * @param arm     机械臂
 * @param vision  视觉
 */
Mission::Mission(Chassis& chassis, Arm& arm, Vision& vision)
    : chassis_(chassis),
      arm_(arm),
      vision_(vision)
{
}

/**
 * @brief 初始化到待机状态。
 */
void Mission::Init(void)
{
    Enter(MissionState::Idle);
}

/**
 * @brief 读任务码、生成计划、开始执行。
 *
 * 没读到任务码就直接进 `Fault`——比赛里没有任务码等于没有任务，
 * 继续乱跑只会拿更低的分。
 */
void Mission::Start(void)
{
    char task_code[kTaskCodeMaxLen + 1U] = {};

    if (!vision_.GetTaskCode(task_code, sizeof(task_code)))
    {
        Enter(MissionState::Fault);
        return;
    }

    BuildPlan(task_code);
    step_index_ = 0U;
    Enter((plan_len_ > 0U) ? MissionState::Navigating : MissionState::Fault);
}

/**
 * @brief 推进一拍状态机。
 *
 * 每个状态只判断「什么条件下换状态」，不发任何指令——发指令是 `Enter()` 的事。
 */
void Mission::Update(void)
{
    switch (state_)
    {
    case MissionState::Idle:
        break;

    case MissionState::Navigating:
        if (chassis_.IsAtTarget())
        {
            Enter(MissionState::Manipulating);
        }
        break;

    case MissionState::Manipulating:
        if (arm_.IsSettled())
        {
            NextStep();
        }
        break;

    case MissionState::Returning:
        if (chassis_.IsAtTarget())
        {
            Enter(MissionState::Done);
        }
        break;

    case MissionState::Done:
    case MissionState::Fault:
        break;
    }
}

/**
 * @brief 切换状态，并执行该状态「进入时」的一次性动作。
 *
 * @param state 目标状态
 */
void Mission::Enter(MissionState state)
{
    state_ = state;

    switch (state)
    {
    case MissionState::Idle:
    case MissionState::Done:
    case MissionState::Fault:
        chassis_.Stop();
        break;

    case MissionState::Navigating:
        chassis_.SetTargetPose(ZonePose(plan_[step_index_].zone));
        break;

    case MissionState::Manipulating:
        arm_.Goto(ArmPoseFor(plan_[step_index_].zone, plan_[step_index_].action));
        break;

    case MissionState::Returning:
        chassis_.SetTargetPose(ZonePose(Zone::Start));
        break;
    }
}

/**
 * @brief 进入下一步；没有下一步了就回启停区。
 */
void Mission::NextStep(void)
{
    ++step_index_;
    Enter((step_index_ < plan_len_) ? MissionState::Navigating : MissionState::Returning);
}

/**
 * @brief 把任务码解析成步骤表。
 *
 * @param task_code 视觉读到的任务码字符串
 * @todo 解析任务码 → 决定去哪些区、按什么顺序、每个区做什么动作，
 *       结果写进 plan_ / plan_len_。任务码语义以当届规程为准。
 */
void Mission::BuildPlan(const char* task_code)
{
    (void)task_code;
    plan_len_ = 0U;
}

/**
 * @brief 取某个分区的停靠位姿。
 *
 * @param zone 分区
 * @return 场地坐标系下的位姿，mm / rad
 * @todo 每个区一行 {x, y, theta}。这张表必须实测标定，现在的全 0
 *       表只保证能编译，不代表任何真实坐标。
 */
Pose Mission::ZonePose(Zone zone)
{
    static const Pose kTable[static_cast<uint8_t>(Zone::Count)] = {};
    return kTable[static_cast<uint8_t>(zone)];
}

/**
 * @brief 取某个分区 + 动作对应的机械臂位姿。
 *
 * @param zone   分区
 * @param action 动作
 * @return 对应的机械臂位姿
 * @todo 主要区别是抓取高度：粗加工区最高、地面最低。
 */
ArmPose Mission::ArmPoseFor(Zone zone, Action action)
{
    (void)zone;
    (void)action;
    return ArmPose::Travel;
}
