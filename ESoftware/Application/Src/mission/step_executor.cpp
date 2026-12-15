/**
 * @file    step_executor.cpp
 * @brief   单步执行器：导航 + 动作分发 + 各动作的骨架函数。
 *
 * 真正复杂的抓取/放置逻辑都在本文件下半部分的五个 UpdateXxx() 空函数里，
 * 每个函数上方都写了“这一步要做什么”，按注释补全即可。上半部分只是
 * “先走到站点，再调用动作”的结构胶水，已经可以照着用。
 */

#include "mission/step_executor.hpp"

#include "mission/station_map.hpp"

/**
 * @brief 构造，只保存三个设备引用，不碰硬件。
 */
StepExecutor::StepExecutor(Chassis& chassis, Arm& arm, Vision& vision)
    : chassis_(chassis),
      arm_(arm),
      vision_(vision)
{
}

/**
 * @brief 复位到 Idle，不碰硬件。
 */
void StepExecutor::Init(void)
{
    step_ = PlanStep{};
    phase_ = Phase::Idle;
    status_ = StepStatus::Idle;
}

/**
 * @brief 开始一个新步骤：保存参数并下发导航目标。
 *
 * 导航目标统一从 station_map 取。若站点已经在目标点，底盘会在后续
 * Update() 中很快报 IsAtTarget()，流程照常继续。
 */
void StepExecutor::Start(const PlanStep& step)
{
    step_ = step;
    phase_ = Phase::Navigating;
    status_ = StepStatus::Running;

    chassis_.SetTargetPose(station_map::PoseFor(step.station));
}

/**
 * @brief 推进一拍：先导航，到站后执行动作。
 *
 * 顺序：
 *   - Navigating：失步/堵转直接失败；底盘到位则切到 Acting，并立刻推进
 *     一次动作（让到位和动作发起发生在同一拍）；
 *   - Acting：每拍推进动作，直到动作函数返回 Succeeded 或 Failed。
 */
void StepExecutor::Update(void)
{
    if (status_ != StepStatus::Running)
    {
        return;
    }

    switch (phase_)
    {
    case Phase::Navigating:
        if (chassis_.IsStalled())
        {
            status_ = StepStatus::Failed;
            phase_ = Phase::Idle;
            break;
        }

        if (chassis_.IsAtTarget())
        {
            phase_ = Phase::Acting;
            status_ = UpdateAction();
            if (status_ != StepStatus::Running)
            {
                phase_ = Phase::Idle;
            }
        }
        break;

    case Phase::Acting:
        status_ = UpdateAction();
        if (status_ != StepStatus::Running)
        {
            phase_ = Phase::Idle;
        }
        break;

    case Phase::Idle:
    default:
        break;
    }
}

/**
 * @brief 中止：让底盘停车并回到 Idle。
 *
 * 清掉 Running 状态，Mission 在 Done/Fault 时调用，保证不会继续跑。
 */
void StepExecutor::Abort(void)
{
    phase_ = Phase::Idle;
    status_ = StepStatus::Idle;
    chassis_.Stop();
}

/**
 * @brief 动作阶段的分发器。
 *
 * 每个 SkillKind 对应一个独立的动作函数；把不同站点的动作分开写，
 * 读者可以按比赛流程逐一找到“在哪儿抓、在哪儿放、在哪儿读码”。
 */
StepStatus StepExecutor::UpdateAction(void)
{
    switch (step_.skill)
    {
    case SkillKind::ReadTaskCode:
        return UpdateReadTaskCode();

    case SkillKind::PickFromMaterial:
        return UpdatePickFromMaterial();

    case SkillKind::PlaceAtCoarse:
        return UpdatePlaceAtCoarse();

    case SkillKind::PickFromCoarse:
        return UpdatePickFromCoarse();

    case SkillKind::PlaceAtTemp:
        return UpdatePlaceAtTemp();

    case SkillKind::ReportResult:
        /* 回到启停区就已完成：不需要机械臂动作，统计显示由 Mission 做。 */
        return StepStatus::Succeeded;

    case SkillKind::None:
    case SkillKind::Count:
    default:
        return StepStatus::Failed;
    }
}

/**
 * @brief 二维码板前读任务码（骨架：留空等待实现）。
 *
 * 每拍调用一次。当前只是“等”，永远返回 Running。
 * 具体要把什么写进来，见头文件中的详细注释：
 *   - 视觉对准二维码板（如果需要）；
 *   - 轮询/请求视觉模块扫码；
 *   - 读到任务码返回 Succeeded，超时或模块掉线返回 Failed；
 *   - 只负责“读到”，不解析、不显示。
 */
StepStatus StepExecutor::UpdateReadTaskCode(void)
{
    /* TODO: 读码动作。当前返回 Running，表示“还在等”，流程会停在这里。 */
    return StepStatus::Running;
}

/**
 * @brief 在原料区抓取一个物料（骨架：留空等待实现）。
 *
 * 每拍调用一次；需要按 step_.color 核对颜色，张开夹爪 → 抓取 → 抬起 →
 * 等 arm_.IsSettled()，确认放上车后返回 Succeeded。
 * 详细步骤见头文件注释。
 */
StepStatus StepExecutor::UpdatePickFromMaterial(void)
{
    /* TODO: 原料区抓取动作。 */
    return StepStatus::Running;
}

/**
 * @brief 在粗加工区平面放置物料（骨架：留空等待实现）。
 *
 * 每拍调用一次；需要按 step_.ring 对准目标环，使用粗加工区放置位姿
 * 放下物料，等 arm_.IsSettled() 后返回 Succeeded。
 * 详细步骤见头文件注释。
 */
StepStatus StepExecutor::UpdatePlaceAtCoarse(void)
{
    /* TODO: 粗加工区放置动作。 */
    return StepStatus::Running;
}

/**
 * @brief 在粗加工区取回物料（骨架：留空等待实现）。
 *
 * 每拍调用一次；需要按 step_.ring 对准目标环，使用粗加工区取回位姿
 * 夹取并抬起，等 arm_.IsSettled() 后返回 Succeeded。
 * 详细步骤见头文件注释。
 */
StepStatus StepExecutor::UpdatePickFromCoarse(void)
{
    /* TODO: 粗加工区取回动作。 */
    return StepStatus::Running;
}

/**
 * @brief 在暂存区放置/码垛物料（骨架：留空等待实现）。
 *
 * 每拍调用一次；根据 step_.ring 和目标层数 step_.stack_level：
 *   0 → 平面放到暂存区圆环；
 *   1 → 码垛到第一批同色物料上方。
 * 放稳并收回机械臂后返回 Succeeded。详细步骤见头文件注释。
 */
StepStatus StepExecutor::UpdatePlaceAtTemp(void)
{
    /* TODO: 暂存区平面放置/码垛动作。 */
    return StepStatus::Running;
}
