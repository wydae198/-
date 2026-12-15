/**
 * @file    common/material.hpp
 * @brief   物料颜色和形状：视觉与任务规则共用的同一套词表。
 *
 * 为什么单独放这里：
 *   - 视觉识别物料时要用颜色/形状；
 *   - 任务码解析也要用颜色；
 *   - 两边必须说同一种“颜色编号”，所以只能有一份定义。
 *
 * 颜色编号与竞赛任务码一致：1 红、2 黄、3 蓝、4 绿、5 黑、6 浅蓝；
 * Unknown(0) 只表示“还没识别到/不合法”。
 */

#ifndef __COMMON_MATERIAL_HPP
#define __COMMON_MATERIAL_HPP

#include <cstdint>

/**
 * @brief 物料颜色。
 */
enum class MaterialColor : uint8_t
{
    Unknown = 0U,   /**< 未知，不能用于有效任务 */
    Red = 1U,       /**< 红，任务码数字 1 */
    Yellow = 2U,    /**< 黄，任务码数字 2 */
    Blue = 3U,      /**< 蓝，任务码数字 3 */
    Green = 4U,     /**< 绿，任务码数字 4 */
    Black = 5U,     /**< 黑，任务码数字 5 */
    LightBlue = 6U, /**< 浅蓝，任务码数字 6 */
};

/**
 * @brief 物料形状（视觉识别结果用；任务码只给颜色，不给形状）。
 */
enum class MaterialShape : uint8_t
{
    Unknown = 0U, /**< 还没识别出来 */
    Block,        /**< 方块 */
    Cylinder,     /**< 圆柱 */
    Ball,         /**< 球 */
};

#endif // __COMMON_MATERIAL_HPP
