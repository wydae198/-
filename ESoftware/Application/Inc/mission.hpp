/**
 * @file    mission.hpp
 * @brief   任务层：把「读到的任务码」翻译成一串步骤，然后一步一步执行。
 *
 * 刻意写成「数据 + 执行器」而不是十几个硬编码状态：
 *   - 步骤是数据（MissionStep 数组），换任务码只换数据，不动流程代码；
 *   - 执行器只有四个状态（走 / 操作 / 回起点 / 结束），不需要为每个赛项
 *     动作各写一遍。
 * 这样新增一个「去某区做某个动作」只需要往计划表里加一行。
 */

#ifndef __MISSION_HPP
#define __MISSION_HPP

#include <cstdint>

#include "arm.hpp"
#include "chassis.hpp"
#include "vision.hpp"

/** 一次任务最多包含的步骤数。 */
constexpr uint8_t kPlanMaxLen = 8U;

/**
 * @brief 场地分区，顺序与比赛流程一致。
 */
enum class Zone : uint8_t
{
    Start = 0U, /**< 启停区 */
    Material,   /**< 原料区 */
    Coarse,     /**< 粗加工区 */
    Temp,       /**< 暂存区 */
    Fine,       /**< 精加工区 */
    Product,    /**< 成品区 */
    Count,      /**< 哨兵，不是合法分区 */
};

/**
 * @brief 在某分区要做的动作。
 */
enum class Action : uint8_t
{
    None = 0U, /**< 只是经过或停靠，不操作 */
    Pick,      /**< 抓取 */
    Place,     /**< 放置 */
};

/**
 * @brief 计划里的一步。
 */
struct MissionStep
{
    Zone zone;     /**< 去哪个区 */
    Action action; /**< 到那儿做什么 */
};

/**
 * @brief 任务状态机的四个执行态。
 */
enum class MissionState : uint8_t
{
    Idle = 0U,    /**< 待机，未开始 */
    Navigating,   /**< 正在走向本步的目标分区 */
    Manipulating, /**< 已到位，机械臂正在动作 */
    Returning,    /**< 全部步骤完成，正在回启停区 */
    Done,         /**< 任务完成 */
    Fault,        /**< 任务失败（比如没读到任务码） */
};

/**
 * @brief 任务状态机。
 *
 * 只决定「下一步去哪、做什么」，真正的运动由 `Chassis` 和 `Arm` 各自完成，
 * 本类通过 `IsAtTarget()` / `IsSettled()` 观察它们是否完成。
 */
class Mission
{
public:
    /**
     * @param chassis 底盘，用于移动
     * @param arm     机械臂，用于抓放
     * @param vision  视觉，用于取任务码
     */
    Mission(Chassis& chassis, Arm& arm, Vision& vision);

    /** @brief 初始化到待机状态。 */
    void Init(void);

    /**
     * @brief 推进一拍状态机。每 kMissionDivider 个控制拍调用一次。
     * @note 只判断「什么条件下换状态」，动作都放在 `Enter()` 里做一次。
     */
    void Update(void);

    /**
     * @brief 读视觉已识别到的任务码，生成计划并开始执行。
     * @note 没读到任务码直接进 `Fault`。
     */
    void Start(void);

    /** @brief 当前状态。 */
    MissionState GetState(void) const { return state_; }

    /** @brief 当前执行到计划中的第几步。 */
    uint8_t GetStepIndex(void) const { return step_index_; }

private:
    /**
     * @brief 把任务码解析成步骤表，写进 plan_ / plan_len_。
     * @param task_code 视觉读到的任务码字符串
     */
    void BuildPlan(const char* task_code);

    /**
     * @brief 切换状态，并执行该状态「进入时」的一次性动作。
     * @param state 目标状态
     */
    void Enter(MissionState state);

    /** @brief 进入下一步；没有下一步了就去回起点状态。 */
    void NextStep(void);

    /**
     * @brief 取某个分区的停靠位姿。
     * @param zone 分区
     * @return 场地坐标系下的位姿，mm / rad
     */
    static Pose ZonePose(Zone zone);

    /**
     * @brief 取某个分区 + 动作对应的机械臂位姿。
     * @param zone   分区
     * @param action 动作
     * @return 对应的机械臂位姿
     */
    static ArmPose ArmPoseFor(Zone zone, Action action);

    Chassis& chassis_; /**< 底盘 */
    Arm& arm_;         /**< 机械臂 */
    Vision& vision_;   /**< 视觉 */

    MissionStep plan_[kPlanMaxLen] = {}; /**< 本次任务的步骤表 */
    uint8_t plan_len_ = 0U;              /**< 步骤表实际长度 */
    uint8_t step_index_ = 0U;            /**< 当前执行到第几步 */

    MissionState state_ = MissionState::Idle; /**< 当前状态 */
};

#endif // __MISSION_HPP
