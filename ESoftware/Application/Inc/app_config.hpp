/**
 * @file    app_config.hpp
 * @brief   应用层集中配置：控制节拍、机械尺寸、速度限制、容差。
 *
 * 这里只放「上层策略」的参数，且全部是编译期常量，改完重新编译才会生效。
 * 板级事实（定时器、引脚、编码器线数、驱动器细分）在 Instance/Src/board.cpp，
 * 两者不要混：前者描述「希望车怎么动」，后者描述「板子长什么样」。
 */

#ifndef __APP_CONFIG_HPP
#define __APP_CONFIG_HPP

#include <cstdint>

/* ============================ 调度 ============================ */

/** 控制拍周期，毫秒。底盘 + 机械臂 + 命令 + 视觉都在这一拍里跑完。 */
constexpr uint32_t kControlPeriodMs = 10U;

/** 任务状态机的周期，毫秒。它不需要 100 Hz，靠下面的分频降到 20 Hz。 */
constexpr uint32_t kMissionPeriodMs = 50U;

/** 控制拍周期，秒。算法一律用秒，调度一律用毫秒。 */
constexpr float kControlPeriodS = static_cast<float>(kControlPeriodMs) / 1000.0f;

/**
 * 任务状态机每多少个控制拍执行一次（当前 = 5，即 50 ms）。
 *
 * @note 任务状态机和底盘跑在同一个任务里，不分两个任务是因为 Mission 会直接
 *       改 Chassis / Arm 的目标，分成两个任务就成了跨任务共享可变状态，
 *       得额外加锁或消息队列——现在没有必要。
 */
constexpr uint32_t kMissionDivider = kMissionPeriodMs / kControlPeriodMs;

/* ============================ 队列深度 ============================ */

/** 上位机命令队列深度，条。 */
constexpr uint32_t kCmdQueueDepth = 8U;

/** 视觉数据队列深度，帧。 */
constexpr uint32_t kVisionQueueDepth = 4U;

/** 姿态数据队列深度，帧。模块 100 Hz，一拍内可能到 2 帧，留 4 够。 */
constexpr uint32_t kImuQueueDepth = 4U;

/* ============================ 底盘机械尺寸 ============================ */

/** 半轴距 a：车体中心到前 / 后轴的纵向距离，mm。必须实测标定。 */
constexpr float kWheelHalfWheelbaseMm = 75.0f;

/** 半轮距 b：车体中心到左 / 右轮的横向距离，mm。必须实测标定。 */
constexpr float kWheelHalfTrackMm = 75.0f;

/* ============================ 底盘速度限制 ============================ */

/** 单方向线速度上限，mm/s。 */
constexpr float kChassisVelMaxMmPerS = 600.0f;

/** 角速度上限，rad/s。 */
constexpr float kChassisOmegaMaxRadPerS = 3.0f;

/** 每拍允许的线速度增量，相当于加速度上限，mm/s²。给大了步进会失步。 */
constexpr float kChassisAccelMmPerS2 = 800.0f;

/** 每拍允许的角速度增量，rad/s²。 */
constexpr float kChassisAngAccelRadPerS2 = 6.0f;

/** 指令速度与实际速度差到这个比例以下算「跟不上」。 */
constexpr float kStallSpeedRatio = 0.5f;

/** 连续这么多拍都跟不上才判失步，防止瞬时抖动误报。 */
constexpr uint32_t kStallFrames = 20U;

/* ============================ 机械臂 ============================ */

/** 关节角速度上限，度/秒。同时是插值的最大步长来源。 */
constexpr float kJointSlewDegPerS = 90.0f;

/** 关节到位容差，度。进入这个范围就算到位，避免在目标附近反复微调。 */
constexpr float kJointToleranceDeg = 0.5f;

/** 夹爪张开角度，度。具体含义由机械结构决定。 */
constexpr float kGripOpenDeg = 0.0f;

/** 夹爪闭合角度，度。 */
constexpr float kGripCloseDeg = 90.0f;

/* ============================ 视觉 ============================ */

/** 任务码最大字符数（不含结尾 0）。 */
constexpr uint8_t kTaskCodeMaxLen = 8U;

/** 超过这个时间没收到有效帧，视为视觉掉线，毫秒。 */
constexpr uint32_t kVisionTimeoutMs = 500U;

/* ============================ 雷达 ============================ */

/** 本节点 ID，1～254。雷达模块按它过滤帧。 */
constexpr uint8_t kRadarNodeId = 1U;

/** 上电后要确认的工作区域，1 或 2；0 表示不选区。 */
constexpr uint8_t kRadarZoneId = 1U;

/** 雷达障碍结果的有效期，毫秒；超过就不该再拿来做避障决策。 */
constexpr uint32_t kRadarResultMaxAgeMs = 1000U;

/**
 * 测距探针的探测范围，mm。只有落在这个闭区间内的障碍才计入 SUMMARY。
 *
 * 下限用来滤掉贴脸杂波，上限用来滤掉远处弱回波；实测时按场地尺寸调，
 * 3000 mm 覆盖 25 格场地的大半个对角线。
 */
constexpr uint32_t kRadarProbeRangeMinMm = 100U;
constexpr uint32_t kRadarProbeRangeMaxMm = 3000U;

/**
 * 测距探针的连续扫描次数；0 表示不限（持续测距，适合边移动物体边看数）。
 *
 * 单次扫描约十几秒（14 圈），调试时改成 0 会一直刷表；只想看一次就保持 1。
 */
constexpr uint32_t kRadarProbeScanCount = 1U;

#endif // __APP_CONFIG_HPP
