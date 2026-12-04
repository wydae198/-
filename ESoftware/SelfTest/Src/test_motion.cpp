/**
 * @file    test_motion.cpp
 * @brief   motion 用例：把每一个已经接到板子上的执行器都驱动一遍。
 *
 * 这是整个自检里唯一真正验证「机械部分能按命令动」的用例。它逐个部位执行
 * 「使能 → 正转 → 停 → 反转 → 停 → 失能」，报告里在每一次动作之前打出
 * `>> 部位名 forward`，人站在车边就知道现在该看哪一根轴。
 *
 * 判定分两档：
 *   - 轮子：有编码器，除了看它转，还要断言方向与转速。方向错说明 DIR 极性
 *     接反；转速差得远说明减速比、编码器线数或细分数三者之一标定错了。
 *   - 关节：没有任何反馈，只驱动、只报告。它到底走没走，靠人看。
 *
 * 没接线的部位（board.cpp 里定时器还是 nullptr）报 skip，不计入失败：那不是
 * 「测过了没问题」，而是「这一路还没接」。
 */

#include "self_test.hpp"

#include "board.hpp"
#include "board_config.hpp"
#include "bsp_encoder.hpp"
#include "bsp_stepper.hpp"
#include "cmsis_os2.h"
#include "self_test_config.hpp"
#include "test_report.hpp"

#include <cmath>

/** 一个轮子：驱动 + 编码器反馈。索引与 board.hpp 的 kWheel* 一致。 */
struct WheelSlot
{
    const char* name;
    Stepper* stepper;
    Encoder* encoder;
};

/** 一个机械臂关节：只有驱动，没有编码器。索引与 board.cpp 的 g_arm_joint 一致。 */
struct JointSlot
{
    const char* name;
    Stepper* stepper;
};

/** 部位表。顺序即执行顺序，改这里就等于改自检的覆盖面。 */
static const WheelSlot kWheels[kWheelCount] = {
    {"wheel lf", &g_stepper[0], &g_encoder[0]},
    {"wheel rf", &g_stepper[1], &g_encoder[1]},
    {"wheel lb", &g_stepper[2], &g_encoder[2]},
    {"wheel rb", &g_stepper[3], &g_encoder[3]},
};

static const JointSlot kJoints[kJointCount] = {
    {"joint base", &g_arm_joint[0]},
    {"joint shoulder", &g_arm_joint[1]},
    {"joint elbow", &g_arm_joint[2]},
    {"joint wrist", &g_arm_joint[3]},
    {"joint gripper", &g_arm_joint[4]},
};

/**
 * @brief 驱动一路步进转一段，返回结束时的编码器读数。
 *
 * 编码器按 kSelftestSampleMs 的窗口采样，而不是每个控制拍都采：10 rpm 下一个
 * 10 ms 里只有 2 个计数，量化误差高达 50%，而 100 ms 窗口有 22 个计数，
 * 误差降到 5% 以内，再经低通就够判定了。
 *
 * @param stepper 要驱动的步进
 * @param encoder 采样用的编码器，nullptr 表示这一路没有反馈
 * @param rpm     转速，rev/min，负值表示反转
 * @return 结束时的实测转速；没有编码器时返回 0
 */
static float RunSlot(Stepper& stepper, Encoder* encoder, float rpm)
{
    if (encoder != nullptr)
    {
        encoder->Reset();
    }

    stepper.Enable(true);
    stepper.SetSpeed(rpm);

    uint32_t wake_tick = osKernelGetTickCount();
    uint32_t elapsed_ms = 0U;
    uint32_t sample_ms = 0U;

    while (elapsed_ms < kSelftestMotionMs)
    {
        wake_tick += kSelftestTickMs;
        osDelayUntil(wake_tick);

        elapsed_ms += kSelftestTickMs;
        sample_ms += kSelftestTickMs;

        if ((encoder != nullptr) && (sample_ms >= kSelftestSampleMs))
        {
            encoder->Update(static_cast<float>(sample_ms) / 1000.0f);
            sample_ms = 0U;
        }
    }

    stepper.SetSpeed(0.0f);
    stepper.Enable(false);

    return (encoder != nullptr) ? encoder->GetRpm() : 0.0f;
}

/**
 * @brief 检查一个轮子的正转与反转。
 *
 * 编码器本身没接线时（板子上少见但可能：轮子接了、编码器还没接）退化成
 * 「只驱动不判定」，报 skip 而不是假装通过。
 *
 * @param slot 轮子槽位
 * @return 四条断言都成立返回 true；skip 也返回 true，但会计入 skip 数
 */
static bool CheckWheel(const WheelSlot& slot)
{
    if (!slot.stepper->IsReady())
    {
        Report_Skip(slot.name, "no timer");
        return true;
    }

    if (!slot.encoder->IsReady())
    {
        Report_Move(slot.name, true);
        RunSlot(*slot.stepper, nullptr, kSelftestWheelMotorRpm);
        Report_Move(slot.name, false);
        RunSlot(*slot.stepper, nullptr, -kSelftestWheelMotorRpm);
        Report_Skip(slot.name, "no encoder");
        return true;
    }

    bool ok = true;

    Report_Move(slot.name, true);
    const float forward = RunSlot(*slot.stepper, slot.encoder, kSelftestWheelMotorRpm);
    Report_Value(slot.name, "fwd", forward);
    ok &= Report_CheckNamed(slot.name, forward > kSelftestMinRpm, "fwd: no pulse, check EN/DIR/step wiring");
    ok &= Report_CheckNamed(slot.name, std::fabs(forward - kSelftestWheelRpm) <= kSelftestRpmTolerance,
                            "fwd: rpm out of range, check gear ratio / counts per rev / microstep");

    Report_Move(slot.name, false);
    const float reverse = RunSlot(*slot.stepper, slot.encoder, -kSelftestWheelMotorRpm);
    Report_Value(slot.name, "rev", reverse);
    ok &= Report_CheckNamed(slot.name, reverse < -kSelftestMinRpm, "rev: no pulse, check DIR polarity");
    ok &= Report_CheckNamed(slot.name, std::fabs(reverse + kSelftestWheelRpm) <= kSelftestRpmTolerance,
                            "rev: rpm out of range, check gear ratio / counts per rev / microstep");

    return ok;
}

/**
 * @brief 驱动一个关节正转再反转。
 *
 * 关节没有编码器，也没有限位状态参与判定——限位由 gpio 用例单独报告。这里只
 * 负责让它动，且转速取得很小（kSelftestJointMotorRpm），避免顶到机械限位。
 *
 * @param slot 关节槽位
 * @return 永远返回 true：没接线算 skip，接线了则「动没动」由人判定
 */
static bool CheckJoint(const JointSlot& slot)
{
    if (!slot.stepper->IsReady())
    {
        Report_Skip(slot.name, "no timer");
        return true;
    }

    Report_Move(slot.name, true);
    RunSlot(*slot.stepper, nullptr, kSelftestJointMotorRpm);

    Report_Move(slot.name, false);
    RunSlot(*slot.stepper, nullptr, -kSelftestJointMotorRpm);

    return true;
}

void Test_MotionInit(void)
{
    /* 只初始化接线的实例。没接线的不进 isReady() 分支，也就不会在 nullptr
     * 定时器上调 Init()——那正是正式固件上电 HardFault 的原因。 */
    for (uint8_t i = 0U; i < kWheelCount; ++i)
    {
        if (kWheels[i].stepper->IsReady())
        {
            kWheels[i].stepper->Init();
        }

        if (kWheels[i].encoder->IsReady())
        {
            kWheels[i].encoder->Init();
        }
    }

    for (uint8_t i = 0U; i < kJointCount; ++i)
    {
        if (kJoints[i].stepper->IsReady())
        {
            kJoints[i].stepper->Init();
        }
    }
}

bool Test_Motion(void)
{
    bool ok = true;

    for (uint8_t i = 0U; i < kWheelCount; ++i)
    {
        ok &= CheckWheel(kWheels[i]);
    }

    for (uint8_t i = 0U; i < kJointCount; ++i)
    {
        ok &= CheckJoint(kJoints[i]);
    }

    return ok;
}
