/**
 * @file    mission/step_executor.hpp
 * @brief   单步执行器：把计划里的一行 PlanStep 真正做出来。
 *
 * 它只回答一个问题：“这一行步骤做完了没有？”
 *   - 阶段一 Navigating：让底盘开到 step.station 对应的停靠位姿；
 *   - 阶段二 Acting    ：到站后根据 step.skill 执行具体动作
 *                        （读码 / 抓 / 放 / 取 / 码垛 / 收尾）。
 *
 * 它不知道当前是第几批、下一步去哪、比分是多少——那是 Mission 的职责。
 * 它也不生成计划——那是 TaskPlanner 的职责。这样每个类只做一件事：
 *
 *   Mission（导演） ──调用──> StepExecutor（演员） ──调用──> Chassis / Arm / Vision
 *
 * 调用约定：
 *   - Start(step) 开始新的一步；
 *   - Update() 每拍调用一次推进内部状态（由 app_runtime 每拍调用）；
 *   - GetStatus() 供 Mission 查询：Running / Succeeded / Failed；
 *   - Abort() 在任务失败或完成时兜底停车、回到 Idle。
 */

#ifndef __MISSION_STEP_EXECUTOR_HPP
#define __MISSION_STEP_EXECUTOR_HPP

#include <cstdint>

#include "device/arm.hpp"
#include "device/chassis.hpp"
#include "device/vision.hpp"
#include "mission/mission_plan.hpp"

/**
 * @brief 单个步骤的执行状态。
 */
enum class StepStatus : uint8_t
{
    Idle = 0U, /**< 还没有开始 */
    Running,   /**< 正在导航/正在动作 */
    Succeeded, /**< 本步已经完整做完 */
    Failed,    /**< 本步失败（导航失步、抓取/放置失败等） */
};

class StepExecutor
{
public:
    /**
     * @param chassis 底盘：负责开到站点
     * @param arm     机械臂：负责抓取/放置/码垛
     * @param vision  视觉：读任务码、识别物料颜色/位置
     */
    StepExecutor(Chassis& chassis, Arm& arm, Vision& vision);

    /** @brief 复位到 Idle，不碰硬件。 */
    void Init(void);

    /**
     * @brief 开始执行一个新的步骤。
     * @param step 计划中的一行，函数会保存一份拷贝，调用方不必保证生命周期
     *
     * 做的事情：保存步骤 → 状态置 Running → 让底盘开往
     * station_map::PoseFor(step.station)。导航到位后会在 Update() 里自动
     * 进入动作阶段。
     */
    void Start(const PlanStep& step);

    /**
     * @brief 推进一拍：导航阶段检查是否到位，动作阶段推进具体技能。
     *
     * @note 必须每个控制拍调用一次（当前由 app_runtime 调用）。视觉/机械臂
     *       动作通常在 100 Hz 下推进，不能只在 Mission 的 20 Hz 里调用。
     */
    void Update(void);

    /**
     * @brief 中止当前步骤：立即让底盘停车并把执行器复位到 Idle。
     * @note 目前只停底盘；机械臂如果要急停，应在 Arm 层增加 Stop()，
     *       由这里在异常/收尾时一并调用。
     */
    void Abort(void);

    /** @brief 当前执行状态。 */
    StepStatus GetStatus(void) const { return status_; }

    /** @brief 当前步骤是否已完整成功。 */
    bool IsSucceeded(void) const { return status_ == StepStatus::Succeeded; }

    /** @brief 当前步骤是否失败。 */
    bool HasFailed(void) const { return status_ == StepStatus::Failed; }

    /** @brief 正在执行（或刚执行完）的步骤副本，调试用。 */
    const PlanStep& GetStep(void) const { return step_; }

private:
    /** @brief 执行器内部的两个阶段。 */
    enum class Phase : uint8_t
    {
        Idle = 0U,  /**< 没有在执行任何步骤 */
        Navigating, /**< 正让底盘开往目标站点 */
        Acting,     /**< 已到站，正在做机械臂/视觉动作 */
    };

    /**
     * @brief 动作阶段的分发器：根据 step_.skill 调用对应动作函数。
     * @return 该动作函数返回的 Running / Succeeded / Failed
     */
    StepStatus UpdateAction(void);

    /**
     * @brief 二维码板前读任务码（每拍调用）。
     * @return Running=还没读到；Succeeded=视觉已给出任务码；Failed=判定失败
     *
     * @par 这个函数要做什么
     * 1. 到站后可能需要让底盘做小幅视觉对准（二维码板位置随机）；
     * 2. 轮询 Vision 的任务码（或请求视觉模块重新扫码），读到即可返回 Succeeded；
     * 3. 如果需要超时，记录进入本动作的时刻/拍数，超时返回 Failed；
     * 4. 不在这里解析任务码，也不在这里显示任务码——解析/显示由 Mission 做。
     * 当前可以简单地等 Vision 给出任务码。
     *
     * @todo 当前空实现，始终返回 Running（表示“还在等”）。
     */
    StepStatus UpdateReadTaskCode(void);

    /**
     * @brief 在原料区抓取一个物料（每拍调用）。
     * @return Running=动作进行中；Succeeded=已把物料稳定放上车；Failed=抓空/颜色不对等
     *
     * @par 这个函数要做什么
     * 1. 用 step_.color 核对视觉看到的原料颜色是否符合任务顺序，不符要返回 Failed；
     * 2. 用可用的 ArmPose 张开夹爪、下降到原料区抓取位（对应旧 PoseTable 的
     *    地面抓取位），夹紧；
     * 3. 抬起/收回到搬运姿态，等 arm_.IsSettled() 为真；
     * 4. 确认物料已离开原料区、稳定在车上之后才返回 Succeeded，
     *    因为规程要求“放上车之后才能抓下一个”。
     * 5. 夹爪角度见 app_config.hpp 的 kGripOpenDeg / kGripCloseDeg。
     *
     * @todo 当前空实现，始终返回 Running。
     */
    StepStatus UpdatePickFromMaterial(void);

    /**
     * @brief 在粗加工区把当前物料平面放到指定圆环（每拍调用）。
     * @return Running=进行中；Succeeded=已准确放好且机械臂收回；Failed=失败
     *
     * @par 这个函数要做什么
     * 1. 根据 step_.ring（Ring1~Ring6）确定放置位置；必要时借助视觉对准圆环；
     * 2. 选粗加工区放置位姿（旧 ArmPose::PlaceCoarse），张开夹爪放下；
     * 3. 抬起/收回，等 arm_.IsSettled()；确认放置稳定后返回 Succeeded；
     * 4. 注意：平面放置的准确度按“能否看到对应圆环外圈”评分，不要压偏。
     *
     * @todo 当前空实现，始终返回 Running。
     */
    StepStatus UpdatePlaceAtCoarse(void);

    /**
     * @brief 在粗加工区把本批物料从指定圆环取回车上（每拍调用）。
     * @return Running=进行中；Succeeded=已取回并收回机械臂；Failed=失败
     *
     * @par 这个函数要做什么
     * 1. 根据 step_.ring 对准粗加工区的目标圆环/物料；
     * 2. 选粗加工区取回位姿（旧 ArmPose::PickHigh），夹紧并抬起；
     * 3. 等 arm_.IsSettled()，确认物料稳定在车上后返回 Succeeded。
     *
     * @todo 当前空实现，始终返回 Running。
     */
    StepStatus UpdatePickFromCoarse(void);

    /**
     * @brief 在暂存区放置一个物料：平面放置或码垛到第一批上（每拍调用）。
     * @return Running=进行中；Succeeded=已放稳且机械臂收回；Failed=失败
     *
     * @par 这个函数要做什么
     * 1. 根据 step_.ring 找到暂存区目标圆环；
     * 2. 根据 step_.stack_level 选择放法：
     *    - 0：平面放到圆环上（旧 ArmPose::PlaceRing）；
     *    - 1：码垛到第一批同色物料上方（新增 ArmPose::PlaceStack），
     *         颜色必须一致且第一批物料已正确在此环上；
     * 3. 张开夹爪 → 抬起/收回 → 等 arm_.IsSettled() → 返回 Succeeded；
     * 4. 通过视觉/传感器确认已平稳放置后再成功，不要“放下就报成功”。
     *
     * @todo 当前空实现，始终返回 Running。
     */
    StepStatus UpdatePlaceAtTemp(void);

    Chassis& chassis_; /**< 底盘 */
    Arm& arm_;         /**< 机械臂 */
    Vision& vision_;   /**< 视觉 */

    PlanStep step_{};                      /**< 当前正在执行的步骤副本 */
    Phase phase_ = Phase::Idle;            /**< 当前执行阶段 */
    StepStatus status_ = StepStatus::Idle; /**< 对外报告的状态 */
};

#endif // __MISSION_STEP_EXECUTOR_HPP
