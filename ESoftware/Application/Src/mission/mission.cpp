/**
 * @file    mission.cpp
 * @brief   任务导演：读码阶段 + 计划播放 + 统计收尾。
 *
 * 本文件只做流程编排，不做具体运动控制，也不解析任务码：
 *   - 解析交给 task_code::Parse；
 *   - 生成计划交给 task_planner::BuildPlan；
 *   - 执行单个步骤交给 StepExecutor。
 * 这样读者可以一眼看出“什么阶段谁负责”，每个空函数都集中在对应的模块里。
 */

#include "mission/mission.hpp"

#include "mission/task_code_parser.hpp"
#include "mission/task_planner.hpp"

/**
 * @brief 构造，只保存三个协作者引用。
 */
Mission::Mission(Vision& vision, StepExecutor& executor, DisplayService& display)
    : vision_(vision),
      executor_(executor),
      display_(display)
{
}

/**
 * @brief 复位到 Idle，清空上一次任务留下的数据。
 */
void Mission::Init(void)
{
    plan_ = MissionPlan{};
    step_index_ = 0U;
    stats_.Reset();
    fault_ = MissionFault::None;
    state_ = MissionState::Idle;
}

/**
 * @brief 一键启动：进入读码阶段。
 *
 * 只允许在 Idle / Done / Fault 时启动；正在执行或读码时重复的启动命令
 * 会被忽略，避免比赛中误触把流程打乱。
 */
void Mission::Start(void)
{
    if (state_ != MissionState::Idle && state_ != MissionState::Done &&
        state_ != MissionState::Fault)
    {
        return;
    }

    plan_ = MissionPlan{};
    step_index_ = 0U;
    stats_.Reset();
    fault_ = MissionFault::None;
    state_ = MissionState::ReadingQr;

    /* 读码也是计划中的“一行”：去二维码板 + 到站后等任务码。
     * 之后的完整计划要等读到任务码才能生成，所以先执行这一行。 */
    PlanStep read_step{};
    read_step.station = Station::QrBoard;
    read_step.skill = SkillKind::ReadTaskCode;
    executor_.Start(read_step);
}

/**
 * @brief 推进流程：只看执行器状态，决定进入哪个阶段。
 *
 * 注意本函数不负责推进执行器（执行器由 app_runtime 每拍 Update），
 * 也不直接调底盘/机械臂，因此流程控制和真实运动解耦。
 */
void Mission::Update(void)
{
    switch (state_)
    {
    case MissionState::Idle:
        break;

    case MissionState::ReadingQr:
        if (executor_.HasFailed())
        {
            Fail(MissionFault::StepFailed);
        }
        else if (executor_.IsSucceeded())
        {
            HandleTaskCodeReady();
        }
        break;

    case MissionState::Executing:
        if (executor_.HasFailed())
        {
            Fail(MissionFault::StepFailed);
        }
        else if (executor_.IsSucceeded())
        {
            AdvancePlan();
        }
        break;

    case MissionState::Done:
    case MissionState::Fault:
        break;
    }
}

/**
 * @brief 读码成功：取任务码、显示、解析并生成计划。
 *
 * 失败的任何一步（视觉没给码 / 解析失败 / 计划无效）都进入 Fault，
 * 不会继续乱跑。
 */
void Mission::HandleTaskCodeReady(void)
{
    char task_code[kTaskCodeMaxLen + 1U] = {};

    if (!vision_.GetTaskCode(task_code, sizeof(task_code)))
    {
        Fail(MissionFault::TaskCodeUnavailable);
        return;
    }

    /* 规程要求：读到任务码后立即显示在显示装置上。 */
    display_.ShowTaskCode(task_code);

    BeginPlan(task_code);
}

/**
 * @brief 解析任务码并开始播放生成出来的计划。
 */
void Mission::BeginPlan(const char* task_code)
{
    const TaskCodeParseResult parsed = task_code::Parse(task_code);
    if (!parsed.Ok())
    {
        Fail(MissionFault::TaskCodeInvalid);
        return;
    }

    plan_ = task_planner::BuildPlan(parsed.spec);
    if (!plan_.valid || plan_.count == 0U)
    {
        Fail(MissionFault::PlanInvalid);
        return;
    }

    step_index_ = 0U;
    state_ = MissionState::Executing;
    executor_.Start(plan_.steps[step_index_]);
}

/**
 * @brief 当前步骤成功完成：计分 → 启动下一步或收尾。
 */
void Mission::AdvancePlan(void)
{
    RecordStepOutcome(plan_.steps[step_index_]);

    ++step_index_;

    if (step_index_ >= plan_.count)
    {
        Finish();
        return;
    }

    executor_.Start(plan_.steps[step_index_]);
}

/**
 * @brief 把成功完成的步骤计入正确抓取/放置统计。
 */
void Mission::RecordStepOutcome(const PlanStep& step)
{
    switch (step.skill)
    {
    case SkillKind::PickFromMaterial:
    case SkillKind::PickFromCoarse:
        stats_.RecordPick(true);
        break;

    case SkillKind::PlaceAtCoarse:
    case SkillKind::PlaceAtTemp:
        stats_.RecordPlace(true);
        break;

    default:
        break;
    }
}

/**
 * @brief 任务完成：停车、进入 Done、把最终统计显示出来。
 */
void Mission::Finish(void)
{
    state_ = MissionState::Done;
    executor_.Abort(); /* 已回到启停区，停车收尾 */
    display_.ShowResult(stats_.PickCorrect(), stats_.PlaceCorrect());
}

/**
 * @brief 进入故障：记录原因并立即停车。
 */
void Mission::Fail(MissionFault reason)
{
    state_ = MissionState::Fault;
    fault_ = reason;
    executor_.Abort();
}
