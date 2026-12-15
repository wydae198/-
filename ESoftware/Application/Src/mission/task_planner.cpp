/**
 * @file    task_planner.cpp
 * @brief   任务规划器（骨架：函数体留空，等待按注释补全）。
 */

#include "mission/task_planner.hpp"

namespace task_planner
{
/**
 * @brief 把任务规格翻译成完整步骤表。
 *
 * @param spec 已解析成功的任务规格
 * @return 步骤表；规格非法或无法确定码垛位置时返回 valid=false
 *
 * @todo 当前是骨架占位，直接返回空计划。
 *
 * 实现建议（按顺序填，不要跳步骤）：
 *   1. 若 !spec.valid，直接返回空计划；
 *   2. 写一个小工具函数 AppendStep(plan, step)，负责把一行加入 steps[count]，
 *      并在 count 达到 kMaxPlanSteps 时返回失败，避免越界；
 *   3. 依次为 First、Second 两批生成同样的 4 段流程：
 *        a. 原料区取 3 个：SkillKind::PickFromMaterial，颜色取该批 colors[slot]；
 *        b. 粗加工区放 3 个：SkillKind::PlaceAtCoarse，ring 取该批 rings[slot]；
 *        c. 粗加工区取 3 个：SkillKind::PickFromCoarse，ring 取该批 rings[slot]；
 *        d. 暂存区放 3 个：SkillKind::PlaceAtTemp：
 *             - 第一批 ring=first_rings[slot]，stack_level=0；
 *             - 第二批先在 first_colors 中找与 second_colors[slot] 相同的物料，
 *               用它的下标去取 first_rings，找不到则整份计划返回无效；
 *               stack_level=1；
 *   4. 最后追加一步 { Station::Start, SkillKind::ReportResult }；
 *   5. 设置 plan.valid=true、plan.count=实际步数并返回。
 *
 * 当前流程的最终步数应为 25（24 个搬运步骤 + 1 个回站收尾步骤）。
 */
MissionPlan BuildPlan(const TaskSpec& spec)
{
    (void)spec;
    return MissionPlan{};
}
} // namespace task_planner
