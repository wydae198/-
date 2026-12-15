/**
 * @file    mission/task_planner.hpp
 * @brief   任务规划器：把一份 TaskSpec 变成一份可播放的 MissionPlan。
 *
 * 它只做“翻译任务码 → 步骤表”，是纯数据计算：
 *   - 不控制底盘、不读视觉、不依赖 FreeRTOS；
 *   - 同一份 TaskSpec 永远得到同一份 MissionPlan（可单独测试）。
 *
 * 为什么要有它：任务码决定的是“先后顺序、颜色、环号”，如果这些判断散落在
 * Mission 的状态机里，换任务码就要改流程。集中到规划器后，Mission 只管
 * 按步骤表播放。
 */

#ifndef __MISSION_TASK_PLANNER_HPP
#define __MISSION_TASK_PLANNER_HPP

#include "mission/mission_plan.hpp"
#include "mission/task_types.hpp"

namespace task_planner
{
/**
 * @brief 根据任务规格生成整场比赛的步骤表。
 *
 * @param spec 已经解析成功的任务规格（spec.valid 应为 true）
 * @return 生成的计划；规格非法、找不到码垛对应颜色等情况返回 valid=false
 *
 * @par 生成的流程（与比赛规程和流程图一一对应）
 * 对于每一批（First，然后 Second）：
 *   1. 原料区：按任务码的颜色顺序，依次取 3 个物料（每取 1 个一步）；
 *   2. 粗加工区：按任务码规定的顺序，把 3 个物料平面放到各自环号；
 *   3. 粗加工区：按同样的顺序，把 3 个物料从各自环号取回；
 *   4. 暂存区：按顺序放置 3 个物料：
 *        - 第一批：放在 first_rings[slot] 指定的圆环上（平面，stack_level=0）；
 *        - 第二批：按颜色找到第一批同色物料，放到同一环上，并码垛在第一批
 *          物料上（stack_level=1）。如果第二批颜色在第一批里找不到同色物料，
 *          无法确定码垛位置，应返回无效计划。
 * 两批都完成后追加最后一步：
 *   5. 启停区：{ Station::Start, SkillKind::ReportResult }，回到出发点并收尾。
 *
 * 每一步填写的字段：
 *   - station：当前操作所在站点；
 *   - skill：本步动作种类（PickFromMaterial/PlaceAtCoarse/PickFromCoarse/PlaceAtTemp）；
 *   - batch：First 或 Second；
 *   - slot：本批第几个物料（0~2，与颜色顺序一致）；
 *   - color：任务码指定的该物料颜色；
 *   - ring：粗加工区/暂存区使用的环号（原料区抓取时为 None）；
 *   - stack_level：只有暂存区第二批为 1，其余为 0。
 *
 * @par 约定
 * - 按“取 3 个再运走、放 3 个再取 3 个”的批次顺序生成，不要生成
 *   “取一个就跑去粗加工区放一个”的穿插流程；
 * - 生成的 count 不得超过 kMaxPlanSteps，越界时直接返回无效计划，不要
 *   静默截断；
 * - 不要修改输入 spec。
 *
 * @todo 骨架阶段当前直接返回默认（valid=false）计划，请按上面的规则实现。
 */
MissionPlan BuildPlan(const TaskSpec& spec);
} // namespace task_planner

#endif // __MISSION_TASK_PLANNER_HPP
