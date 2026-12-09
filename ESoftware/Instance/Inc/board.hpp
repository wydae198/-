/**
 * @file    board.hpp
 * @brief   板级装配：所有「板子上到底有几个、接在哪个定时器 / 引脚」的事实
 *          都集中在这里。换板子、换引脚、换减速比只改这个文件，上层不动。
 *
 * @warning CubeMX 里还没配置的定时器先留 nullptr，配好后把 board.cpp 里的
 *          对应项换成真实句柄。在换之前上电会在 Board_Init() 里 HardFault——
 *          这是有意的，不要在这些地方加判空把问题藏起来。
 */

#ifndef __BOARD_HPP
#define __BOARD_HPP

#include <cstdint>

#include "board_config.hpp"
#include "bsp_display.hpp"
#include "bsp_encoder.hpp"
#include "bsp_imu.hpp"
#include "bsp_gpio.hpp"
#include "bsp_stepper.hpp"
#include "bsp_stepper_emmv5.hpp"
#include "bsp_uart.hpp"
#include "cmsis_os2.h"

/** 上位机串口：收命令、发波形。 */
extern Uart g_uart;

/** 视觉模块串口：接收目标坐标与任务码。 */
extern Uart g_vision_uart;

/** 姿态模块串口：接收欧拉角。 */
extern Uart g_imu_uart;

/** 板上串口数量。 */
constexpr uint8_t kUartCount = 3U;

/**
 * 板上的所有串口。
 *
 * 中断分发（board.cpp）和控制任务的服务循环（app_runtime.cpp）共用这一张表，
 * 加一路串口只改这里和上面的三个实例。
 */
extern Uart* const g_uarts[kUartCount];

/*
 * 轮子索引。紧挨着数组声明写，因为数组的装配顺序就是索引本身——
 * 分开放在 chassis.hpp 里时，两边靠一句注释维系，写错不报错，车会斜着走。
 */
constexpr uint8_t kWheelLeftFront = 0U;  /**< 左前轮 */
constexpr uint8_t kWheelRightFront = 1U; /**< 右前轮 */
constexpr uint8_t kWheelLeftBack = 2U;   /**< 左后轮 */
constexpr uint8_t kWheelRightBack = 3U;  /**< 右后轮 */

/** 底盘四个轮子的步进电机，索引见上。 */
extern Stepper g_stepper[kWheelCount];
extern EmmV5Stepper g_emmV5Stepper[kWheelCount];

/** 底盘四个轮子的编码器，索引与 g_stepper 一一对应。 */
extern Encoder g_encoder[kWheelCount];

/** 机械臂各关节的步进电机，索引见 arm.hpp 的 kJoint* 常量。 */
extern Stepper g_arm_joint[kJointCount];

/** 机械臂各关节的限位开关，索引与 g_arm_joint 一一对应。 */
extern DigitalIn g_arm_limit[kJointCount];

/** 姿态模块。 */
extern Imu g_imu;

/** 车载显示屏。 */
extern Display g_display;

/**
 * @brief 打开所有外设并绑定接收队列。
 * @param cmd_queue    上位机命令队列，元素类型 Uart::Frame
 * @param vision_queue 视觉数据队列，元素类型 Uart::Frame
 * @param imu_queue    姿态数据队列，元素类型 Uart::Frame
 * @note 必须在 App_Init() 里、所有设备对象构造完之后调用。
 */
void Board_Init(osMessageQueueId_t cmd_queue, osMessageQueueId_t vision_queue, osMessageQueueId_t imu_queue);

#endif // __BOARD_HPP
