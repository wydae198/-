/**
 * @file    self_test_config.hpp
 * @brief   自检的全部可调参数，集中在这一个文件里。
 *
 * 自检固件和正式固件共用同一套源码，靠 CMake 的 APP_SELFTEST 开关切换。
 * 这个文件是「按什么条件判合格」的唯一事实源：换减速比、换细分数、觉得转得
 * 太快或太慢，都只改这里。
 *
 * @note 哪些部位已经接线不写在这里。那是板子的事实，由 Stepper::IsReady() /
 *       Encoder::IsReady() 从实例本身读出来——board.cpp 里是 nullptr 就是没接，
 *       自检自动报 skip。接线之后不需要回来改这个文件。
 */

#ifndef __SELF_TEST_CONFIG_HPP
#define __SELF_TEST_CONFIG_HPP

#include <cstdint>

/* ============================ 节拍 ============================ */

/** 自检循环的基本节拍，毫秒。 */
constexpr uint32_t kSelftestTickMs = 10U;

/**
 * 编码器采样窗口，毫秒，必须是 kSelftestTickMs 的整数倍。
 *
 * 取得比一个控制拍长，是为了让每窗至少落进几个计数：10 rpm 下 100 ms 只有
 * 22 个计数，再短就被 ±1 的量化误差淹没。
 */
constexpr uint32_t kSelftestSampleMs = 100U;

/** 每个方向持续多久，毫秒。越长编码器读数越准，但自检越慢。 */
constexpr uint32_t kSelftestMotionMs = 1500U;

/* ============================ motion：轮子 ============================ */

/** 施加给轮子驱动的转速，rev/min，指电机轴。 */
constexpr float kSelftestWheelMotorRpm = 300.0f;

/**
 * 编码器应当读到的转速，rev/min。
 *
 * 电机 300 rpm 经 30:1 减速箱后，轮子（编码器所在轴）是 10 rpm。
 * 这个数由 board.cpp 的 kEncoderCountsPerRev 与减速比推导，改标定必须同步改这里。
 */
constexpr float kSelftestWheelRpm = 10.0f;

/** 实测转速与期望值的允许偏差，rev/min。100 ms 窗口的量化误差约 0.5。 */
constexpr float kSelftestRpmTolerance = 3.0f;

/** 判「转起来了」的最小转速绝对值，rev/min。低于它认为没有脉冲输出。 */
constexpr float kSelftestMinRpm = 0.5f;

/* ============================ motion：机械臂关节 ============================ */

/**
 * 施加给关节驱动的转速，rev/min，指电机轴。
 *
 * 关节没有编码器，自检无法判定它到底走没走，只能驱动起来让人看。转速故意取
 * 小：五个关节的减速比和行程都还没标定，转快了容易顶到机械限位。
 */
constexpr float kSelftestJointMotorRpm = 10.0f;

/* ============================ uart ============================ */

/** 命令队列深度，条。 */
constexpr uint32_t kSelftestQueueDepth = 8U;

/** 等发送完成的最长时间，毫秒。超时就放弃这一帧，避免自检卡死。 */
constexpr uint32_t kSelftestTxTimeoutMs = 100U;

/** 等上位机回帧的时间，毫秒。 */
constexpr uint32_t kSelftestRxWaitMs = 300U;

/**
 * 是否做串口回环测试。
 *
 * 只有把上位机串口的 TX 与 RX 短接时才置 true；否则发出去的字节收不回来，
 * 断言必然失败。默认 false，此时只检查发送通路并在报告里打印收到的帧数。
 */
constexpr bool kSelftestUartLoopback = false;

/** 回环测试使用的载荷。不能用 0x01 这类真实命令字，避免被误解析。 */
constexpr char kSelftestLoopbackText[] = "LOOP";

#endif // __SELF_TEST_CONFIG_HPP
