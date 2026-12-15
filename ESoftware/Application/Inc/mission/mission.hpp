/**
 * @file    mission/mission.hpp
 * @brief   任务层（导演）：等待一键启动 → 读码 → 执行计划 → 回站 → 显示统计。
 *
 * 重构后的职责划分：
 *   - TaskCodeParser：字符串 → TaskSpec（翻译任务码）
 *   - TaskPlanner   ：TaskSpec → MissionPlan（生成剧本）
 *   - StepExecutor  ：执行剧本里的一行（演员）
 *   - Mission       ：只决定“现在处于哪个阶段、下一步交给谁”，
 *                     不直接控制底盘/机械臂，也不自己解析任务码。
 *
 * 比赛流程与 Mission 阶段的对应关系：
 *
 *   裁判发令“一键启动”
 *        │
 *        ▼
 *   [ReadingQr]  去二维码板前，等视觉交出任务码
 *        │  读到任务码：立即显示 → 解析 → 生成 MissionPlan
 *        ▼
 *   [Executing]  按计划一步一步执行：
 *                原料区取 3 → 粗加工区放 3 → 粗加工区取 3 → 暂存区放 3
 *                → 第二批重复以上四段（暂存区改为码垛）
 *                → 最后一步回启停区
 *        │  所有步骤成功
 *        ▼
 *   [Done]       停在启停区，显示“正确抓取数/正确放置数”
 *
 *   任何阶段出错（任务码读不到、格式不对、计划生成失败、某步执行失败）
 *        ▼
 *   [Fault]      底盘立即停车，记录失败原因，等待人工处理
 *
 * 调度约定：
 *   - Mission::Update() 每 kMissionDivider 个控制拍调用一次（当前 20 Hz）；
 *   - StepExecutor::Update() 由 app_runtime 每个控制拍调用一次（100 Hz），
 *     所以导航和机械臂动作不会因为 Mission 降频而变慢；
 *   - Mission 只读取 StepExecutor 的状态，并在确认一步成功后启动下一步。
 */

#ifndef __MISSION_MISSION_HPP
#define __MISSION_MISSION_HPP

#include <cstdint>

#include "device/display_service.hpp"
#include "device/vision.hpp"
#include "mission/mission_plan.hpp"
#include "mission/mission_stats.hpp"
#include "mission/step_executor.hpp"

/**
 * @brief 任务的大阶段。
 */
enum class MissionState : uint8_t
{
    Idle = 0U, /**< 待机，等待一键启动 */
    ReadingQr, /**< 正去二维码板并等待视觉返回任务码 */
    Executing, /**< 正在按 MissionPlan 逐步执行 */
    Done,      /**< 已回到启停区并显示统计 */
    Fault,     /**< 发生错误，已停车 */
};

/**
 * @brief 进入 Fault 时的具体原因，方便调试/显示。
 */
enum class MissionFault : uint8_t
{
    None = 0U,           /**< 没有故障 */
    TaskCodeUnavailable, /**< 视觉回答“没有任务码” */
    TaskCodeInvalid,     /**< 任务码解析失败（格式/数字非法） */
    PlanInvalid,         /**< 任务码解析成功但无法生成有效计划 */
    StepFailed,          /**< StepExecutor 报告某一步失败 */
    Count,               /**< 哨兵 */
};

class Mission
{
public:
    /**
     * @param vision   提供任务码
     * @param executor 执行单个计划步骤
     * @param display  显示任务码和最终统计
     */
    Mission(Vision& vision, StepExecutor& executor, DisplayService& display);

    /** @brief 复位到 Idle：清空计划、步号、统计与故障原因；不碰硬件。 */
    void Init(void);

    /**
     * @brief 一键启动任务。
     *
     * 只在 Idle / Done / Fault 状态下生效；正在执行时重复调用会被忽略。
     * 启动后先进入 ReadingQr 阶段：把“去二维码板 + 读任务码”这一步交给
     * StepExecutor，然后等待任务码。
     */
    void Start(void);

    /**
     * @brief 推进一拍流程判断（每 kMissionDivider 个控制拍调用一次）。
     *
     * 只做阶段之间的决策，不发具体运动指令：
     *   - ReadingQr：执行器失败→Fault；成功→取码、显示、解析、生成计划、进入 Executing；
     *   - Executing：执行器失败→Fault；成功→统计本步、启动下一步或进入 Done；
     *   - Idle/Done/Fault：不做事。
     */
    void Update(void);

    /** @brief 当前阶段。 */
    MissionState GetState(void) const { return state_; }

    /** @brief 当前故障原因；只有 state==Fault 时有意义。 */
    MissionFault GetFault(void) const { return fault_; }

    /** @brief 当前执行到计划中的第几步（0 开始）。 */
    uint8_t GetStepIndex(void) const { return step_index_; }

    /** @brief 本次任务生成的计划（调试/显示用）。 */
    const MissionPlan& GetPlan(void) const { return plan_; }

    /** @brief 当前统计。 */
    const MissionStats& GetStats(void) const { return stats_; }

private:
    /**
     * @brief 读码成功后的处理：取码 → 显示 → 解析 → 生成计划 → 启动第一步。
     *
     * 这是“读码阶段”和“执行阶段”的桥梁：
     *   - 先显示任务码（规程要求读到后立即显示）；
     *   - 解析失败或计划无效都进入 Fault；
     *   - 计划有效则保存 plan_，把 steps[0] 交给 executor_，进入 Executing。
     */
    void HandleTaskCodeReady(void);

    /**
     * @brief 用任务码字符串生成计划并开始执行。
     * @param task_code 视觉读到的任务码字符串
     */
    void BeginPlan(const char* task_code);

    /**
     * @brief 当前步骤成功后：计分、步号 +1，然后启动下一步或收尾。
     */
    void AdvancePlan(void);

    /**
     * @brief 把“成功完成的步骤”计入统计。
     * @param step 刚刚成功完成的步骤
     *
     * 当前约定：抓取类步骤成功记一次正确抓取，放置类步骤成功记一次正确放置；
     * 其余步骤（读码、收尾）不计数。以后若视觉能给出“正确/错误”的精细判定，
     * 只需改这一个函数，不用动流程。
     */
    void RecordStepOutcome(const PlanStep& step);

    /** @brief 所有步骤完成：停车、进入 Done、显示最终统计。 */
    void Finish(void);

    /**
     * @brief 进入 Fault：记录原因并让执行器立即停车。
     * @param reason 故障原因
     */
    void Fail(MissionFault reason);

    Vision& vision_;          /**< 视觉：任务码来源 */
    StepExecutor& executor_;  /**< 单步执行器：动作执行者 */
    DisplayService& display_; /**< 显示：任务码/统计 */

    MissionPlan plan_{};                      /**< 由任务码生成的完整计划 */
    uint8_t step_index_ = 0U;                 /**< 当前执行到第几步 */
    MissionStats stats_{};                    /**< 正确抓取/放置统计 */
    MissionState state_ = MissionState::Idle; /**< 当前阶段 */
    MissionFault fault_ = MissionFault::None; /**< Fault 原因 */
};

#endif // __MISSION_MISSION_HPP
