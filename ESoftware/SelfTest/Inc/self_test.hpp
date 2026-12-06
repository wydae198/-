/**
 * @file    self_test.hpp
 * @brief   自检固件的入口。
 *
 * 自检固件和正式固件是同一份工程，靠 CMake 的 APP_SELFTEST 开关切换：
 * 打开时 App_Init() 只初始化被测试的那几个外设，App_ControlTaskLoop() 在
 * 内核起来之后跑一遍用例、打印报告、然后停机；关闭时行为与原工程完全一致。
 *
 * 之所以要换掉整条初始化路径，是因为 Board_Init() 会去初始化视觉串口和 IMU
 * 串口，而 board.cpp 里这两路目前是 nullptr——正式固件本来就会在该处
 * HardFault，自检固件如果照走这条路，一个用例都跑不到就先崩了。
 */

#ifndef __SELF_TEST_HPP
#define __SELF_TEST_HPP

#include "cmsis_os2.h"

/**
 * @brief 建立自检需要的队列并初始化参与测试的外设。
 *
 * 必须在 osKernelInitialize() 之后调用（内部会 osMessageQueueNew），
 * 由 App_Init() 在自检模式下代替 Board_Init() 承担这块工作。
 */
void SelfTest_Init(void);

/**
 * @brief 依次跑完所有用例并打印报告。返回时全部用例都已有结论。
 *
 * 只能在任务上下文里调用：用例内部用 osDelay / osDelayUntil 计时。
 */
void SelfTest_Run(void);
/**
 * @brief 跑功能测试
 */
void SelfTest_App(void);
/**
 * @brief 停机。用例跑完后必须调用，让自检固件停在一个可观测的稳定状态，
 *        而不是掉回控制循环去驱动一个没有初始化的底盘。
 */

/** @brief 自检自己的接收队列，uart 用例从这里统计收到的帧。 */
extern osMessageQueueId_t g_selftest_targetSpeed_rx_queue;

/* 以下四个是各用例文件的入口，只供 self_test.cpp 的用例表引用 */

bool Test_Algorithm(void);
bool Test_Gpio(void);
bool Test_Motion(void);
bool Test_Uart(void);

/**
 * @brief 初始化 motion 用例要驱动的那些执行器。
 *
 * 单独拆出来，是因为「哪些部位接了线」这个判断必须发生在 Init 阶段，而实际
 * 驱动发生在 Run 阶段。放在同一个文件里，判断依据（Stepper::IsReady）和部位
 * 表（kWheels / kJoints）才在一起，不会两边各写一份。
 */
void Test_MotionInit(void);

#endif // __SELF_TEST_HPP
