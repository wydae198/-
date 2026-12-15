/**
 * @file    mission/mission_plan.hpp
 * @brief   任务计划的数据模型：站点、动作种类、计划步骤、计划表。
 *
 * 这是“剧本”的格式定义，不包含任何执行逻辑：
 *   - 一行 PlanStep 描述“去哪个站点，到了做什么，对哪一批的哪个物料做”；
 *   - MissionPlan 是若干行步骤的有序表，由 TaskPlanner 根据任务码生成；
 *   - Mission 只负责按顺序播放这张表，StepExecutor 只负责执行其中一行。
 *
 * 把“流程”做成数据，而不是写死在状态机 if/else 里：换任务码只需要让
 * TaskPlanner 生成不同的 MissionPlan，执行部分一行都不用改。
 */

#ifndef __MISSION_MISSION_PLAN_HPP
#define __MISSION_MISSION_PLAN_HPP

#include <cstdint>

#include "mission/task_types.hpp"

/**
 * @brief 任务可能停靠的站点。
 *
 * 取值顺序不代表执行顺序，执行顺序完全由 MissionPlan 的步骤表决定。
 * Fine / Product 是留给决赛/后续赛项的站点，当前初赛流程不会生成它们。
 */
enum class Station : uint8_t
{
    Start = 0U, /**< 抽签确定的启停区 */
    QrBoard,    /**< 二维码板前（位置随机，需视觉/现场标定配合） */
    Material,   /**< 原料区 */
    Coarse,     /**< 粗加工区（平面放置/取回） */
    Temp,       /**< 暂存区（平面放置/码垛） */
    Fine,       /**< 精加工区（预留，当前流程不用） */
    Product,    /**< 成品区（预留，当前流程不用） */
    Count,      /**< 哨兵，不是合法站点 */
};

/**
 * @brief 到达站点后要完成的“动作种类”。
 *
 * 每个枚举值都对应 StepExecutor 里的一个动作函数，读者可以直接把
 * 这里的名字和比赛流程里的“抓、放、读码”对上。
 */
enum class SkillKind : uint8_t
{
    None = 0U,        /**< 没有动作，仅作为占位，不应出现在有效计划中 */
    ReadTaskCode,     /**< 在二维码板前等视觉返回任务码 */
    PickFromMaterial, /**< 在原料区抓取本批第 slot 个物料并放上车 */
    PlaceAtCoarse,    /**< 在粗加工区把本批第 slot 个物料平面放到 ring 环 */
    PickFromCoarse,   /**< 在粗加工区从 ring 环按顺序取回本批第 slot 个物料 */
    PlaceAtTemp,      /**< 在暂存区放到 ring 环：stack_level=0 平面，=1 码垛 */
    ReportResult,     /**< 回到启停区后的收尾动作：不操作机械臂，由 Mission 显示统计 */
    Count,            /**< 哨兵，不是合法动作 */
};

/**
 * @brief 计划中的一步。
 *
 * 示例："{ Material, PickFromMaterial, First, slot=0, color=Red }"
 * 表示：去原料区，取第一批的第 1 个物料（红色）。
 *
 * 再示例："{ Temp, PlaceAtTemp, Second, slot=0, ring=Ring2, stack_level=1 }"
 * 表示：去暂存区，把第二批第 1 个物料码垛到 2 号环上第一批物料的上方。
 */
struct PlanStep
{
    Station station = Station::Start;             /**< 这一步要去哪个站点 */
    SkillKind skill = SkillKind::None;            /**< 到站后做什么 */
    BatchId batch = BatchId::First;               /**< 属于哪一批物料 */
    uint8_t slot = 0U;                            /**< 本批第几个物料，0~2 */
    RingId ring = RingId::None;                   /**< 用到的圆环号；不用时为 None */
    MaterialColor color = MaterialColor::Unknown; /**< 这一步处理的物料颜色 */
    uint8_t stack_level = 0U;                     /**< 暂存区层数：0 平面，1 码垛在第一批上 */
};

/**
 * @brief 一次任务最多有多少步。
 *
 * 当前初赛流程的固定步数：
 *   2 批 × (取3 + 放3 + 取3 + 放3) = 24 步
 *   + 回启停区收尾 1 步 = 25 步。
 * 二维码读取由 Mission 在生成计划前单独执行，不放入这张表。
 * 留 32 个位置给后续赛项/调试步骤扩展。
 */
constexpr uint8_t kMaxPlanSteps = 32U;

/**
 * @brief 一份完整的任务计划（“剧本”）。
 *
 * valid=false 表示这不是一份可用计划（比如任务码还没解析成功、第二批颜色
 * 在第一批里找不到同色物料等）。Mission 只能执行 valid=true 且 count>0 的计划。
 */
struct MissionPlan
{
    PlanStep steps[kMaxPlanSteps] = {}; /**< 按执行先后排列的步骤 */
    uint8_t count = 0U;                 /**< 实际有效的步骤数 */
    bool valid = false;                 /**< 整份计划是否有效 */
};

#endif // __MISSION_MISSION_PLAN_HPP
