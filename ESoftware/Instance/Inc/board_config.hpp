/**
 * @file    board_config.hpp
 * @brief   板级数量：只回答「有几个」，不涉及「接在哪里」。
 *
 * 单独拆出来，是为了让 chassis.hpp / arm.hpp 拿到这两个数字时不必 include
 * board.hpp——那个头会连带拉起六个 BSP 头和 cmsis_os2.h，而它们只需要两个整数。
 */

#ifndef __BOARD_CONFIG_HPP
#define __BOARD_CONFIG_HPP

#include <cstdint>

/** 底盘的轮子数，同时也是 g_stepper / g_encoder 数组的长度。 */
constexpr uint8_t kWheelCount = 4U;

/** 机械臂的关节数（含夹爪），同时也是 g_arm_joint / g_arm_limit 的长度。 */
constexpr uint8_t kJointCount = 5U;

#endif // __BOARD_CONFIG_HPP
