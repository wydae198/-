/**
 * @file    mission/task_types.hpp
 * @brief   智能搬运赛项的“名词表”：批次、圆环、任务规格。
 *
 * 这个模块只放比赛规则里的名词：
 *   - 只有纯数据和枚举，不依赖 BSP、FreeRTOS、底盘、机械臂；
 *   - 可以脱离硬件单独阅读、单独测试；
 *   - 任务码解析、计划生成、任务统计全部使用这里的同一套类型。
 *
 * 颜色词表在 `common/material.hpp`：视觉和任务规则共用同一份，
 * 这里不再重复定义 MaterialColor。
 */

#ifndef __MISSION_TASK_TYPES_HPP
#define __MISSION_TASK_TYPES_HPP

#include <cstdint>

#include "common/material.hpp"

/** 每一批需要搬运的物料个数。规程规定每批 3 个。 */
constexpr uint8_t kBatchSize = 3U;

/** 圆环数量，任务码中的环号取值为 1~6。 */
constexpr uint8_t kRingCount = 6U;

/**
 * @brief 第几批物料。
 *
 * First 对应任务码第 1、2 组；Second 对应第 3、4 组。
 * 很多步骤需要一个“批次”参数来决定用哪组颜色/环号，所以单独做成枚举，
 * 不要再用 0/1 这种魔法数字。
 */
enum class BatchId : uint8_t
{
    First = 0U,  /**< 第一批 */
    Second = 1U, /**< 第二批 */
    Count = 2U,  /**< 哨兵，不是合法批次 */
};

/**
 * @brief 圆环编号，对应粗加工区/暂存区地面上的 1~6 号圆环。
 */
enum class RingId : uint8_t
{
    None = 0U,  /**< 不使用圆环（比如原料区抓取、回启停区） */
    Ring1 = 1U, /**< 1 号圆环 */
    Ring2 = 2U, /**< 2 号圆环 */
    Ring3 = 3U, /**< 3 号圆环 */
    Ring4 = 4U, /**< 4 号圆环 */
    Ring5 = 5U, /**< 5 号圆环 */
    Ring6 = 6U, /**< 6 号圆环 */
};

/**
 * @brief 二维码任务码表达出来的完整任务。
 *
 * 以规程示例 "156+123+516+231" 为例：
 *   - first_colors  = { 红, 黑, 浅蓝 }   第一批的抓取顺序/放置顺序
 *   - first_rings   = { 1环, 2环, 3环 }  第一批在粗加工区和暂存区的环号
 *   - second_colors = { 黑, 红, 浅蓝 }   第二批的抓取顺序/放置顺序
 *   - second_rings  = { 2环, 3环, 1环 }  第二批在粗加工区的环号
 *
 * 注意：第二批在暂存区的环号没有单独一组数字。规程要求第二批“按颜色一致”
 * 码垛到第一批物料上，所以它的暂存区环号由第一批同色物料的环号推导出来，
 * 这一步在 TaskPlanner 中完成，不放进任务码结构。
 *
 * valid=false 表示“这不是一份解析成功的任务”。默认全 0 的结构绝不能
 * 拿去生成计划，否则会拿着非法颜色/环号乱跑。
 */
struct TaskSpec
{
    MaterialColor first_colors[kBatchSize] = {};  /**< 第 1 组：第一批颜色顺序 */
    RingId first_rings[kBatchSize] = {};          /**< 第 2 组：第一批放置环号 */
    MaterialColor second_colors[kBatchSize] = {}; /**< 第 3 组：第二批颜色顺序 */
    RingId second_rings[kBatchSize] = {};         /**< 第 4 组：第二批粗加工区环号 */
    bool valid = false;                           /**< 是否是一份可用任务 */
};

#endif // __MISSION_TASK_TYPES_HPP
