/**
 * @file    test_algorithm.cpp
 * @brief   algorithm 用例：不碰任何硬件，验证运动学与里程计的数值正确性。
 *
 * 这组用例的价值在于：底盘走偏时，先能判断到底是算法算错了还是电机没走对。
 * 它跑在最前面，因为一旦它挂了，后面 motion 用例的读数就没有解释的基础。
 */

#include "self_test.hpp"

#include "kinematics.hpp"
#include "odometer.hpp"
#include "test_report.hpp"

#include <cmath>

/** 位移的允许偏差，mm。 */
constexpr float kAlgorithmMmTolerance = 0.01f;

/** 角度的允许偏差，rad。 */
constexpr float kAlgorithmRadTolerance = 0.0001f;

/** 用例里用的半轴距与半轮距，mm。取值不影响结论，只要别为 0。 */
constexpr float kTestHalfWheelbaseMm = 75.0f;
constexpr float kTestHalfTrackMm = 75.0f;

/**
 * @brief 判断两个浮点数是否足够接近。
 * @param actual    实测值
 * @param expected  期望值
 * @param tolerance 允许偏差
 * @return 在偏差内返回 true
 */
static bool Near(float actual, float expected, float tolerance)
{
    return std::fabs(actual - expected) <= tolerance;
}

/**
 * @brief 纯前进时四轮应当同速。
 *
 * 这是麦轮逆解最容易写错的地方：vy 与 omega 项在 lf/rf/lb/rb 里符号各不相同，
 * 一旦抄错，纯前进就会变成原地打转。
 */
static bool CheckInverseForward(void)
{
    const MecanumKinematics kinematics{kTestHalfWheelbaseMm, kTestHalfTrackMm};

    const WheelSpeed wheels = kinematics.Inverse(Velocity{100.0f, 0.0f, 0.0f});

    bool ok = true;
    ok &= Report_Check(Near(wheels.lf, 100.0f, kAlgorithmMmTolerance), "inverse: lf should be 100");
    ok &= Report_Check(Near(wheels.rf, 100.0f, kAlgorithmMmTolerance), "inverse: rf should be 100");
    ok &= Report_Check(Near(wheels.lb, 100.0f, kAlgorithmMmTolerance), "inverse: lb should be 100");
    ok &= Report_Check(Near(wheels.rb, 100.0f, kAlgorithmMmTolerance), "inverse: rb should be 100");

    Report_NoteFloat1("inverse lf", wheels.lf);
    Report_NoteFloat1("inverse rf", wheels.rf);

    return ok;
}

/**
 * @brief 逆解再正解应当回到原值。
 *
 * 这条同时覆盖两个方向的公式：任意一边写错，往返就对不上。
 */
static bool CheckRoundTrip(void)
{
    const MecanumKinematics kinematics{kTestHalfWheelbaseMm, kTestHalfTrackMm};

    const Velocity started{100.0f, -50.0f, 0.8f};
    const Velocity back = kinematics.Forward(kinematics.Inverse(started));

    bool ok = true;
    ok &= Report_Check(Near(back.vx, started.vx, kAlgorithmMmTolerance), "roundtrip: vx");
    ok &= Report_Check(Near(back.vy, started.vy, kAlgorithmMmTolerance), "roundtrip: vy");
    ok &= Report_Check(Near(back.omega, started.omega, kAlgorithmRadTolerance), "roundtrip: omega");

    Report_NoteFloat1("roundtrip vx", back.vx);
    Report_NoteFloat1("roundtrip omega", back.omega);

    return ok;
}

/**
 * @brief 直行 1 m 后里程计应当报告 x = 1000 mm。
 */
static bool CheckOdometerStraight(void)
{
    Odometer odometer;

    constexpr uint32_t kSteps = 100U;
    constexpr float kStepS = 0.01f;
    constexpr float kSpeedMmPerS = 1000.0f;

    for (uint32_t i = 0U; i < kSteps; ++i)
    {
        odometer.Update(Velocity{kSpeedMmPerS, 0.0f, 0.0f}, kStepS);
    }

    const Pose pose = odometer.Get();

    bool ok = true;
    ok &= Report_Check(Near(pose.x, kSpeedMmPerS * kStepS * static_cast<float>(kSteps), kAlgorithmMmTolerance),
                       "odometer: x after straight run");
    ok &= Report_Check(Near(pose.y, 0.0f, kAlgorithmMmTolerance), "odometer: y should stay 0");
    ok &= Report_Check(Near(pose.theta, 0.0f, kAlgorithmRadTolerance), "odometer: theta should stay 0");

    Report_NoteFloat1("odometer x", pose.x);
    Report_NoteFloat1("odometer y", pose.y);

    return ok;
}

/**
 * @brief 原地转 0.5 rad 后位置不该漂移。
 */
static bool CheckOdometerSpin(void)
{
    Odometer odometer;

    constexpr uint32_t kSteps = 100U;
    constexpr float kStepS = 0.01f;
    constexpr float kOmegaRadPerS = 0.5f;

    for (uint32_t i = 0U; i < kSteps; ++i)
    {
        odometer.Update(Velocity{0.0f, 0.0f, kOmegaRadPerS}, kStepS);
    }

    const Pose pose = odometer.Get();

    bool ok = true;
    ok &= Report_Check(Near(pose.theta, kOmegaRadPerS * kStepS * static_cast<float>(kSteps), kAlgorithmRadTolerance),
                       "spin: theta should reach 0.5");
    ok &= Report_Check(Near(pose.x, 0.0f, kAlgorithmMmTolerance), "spin: x should stay 0");
    ok &= Report_Check(Near(pose.y, 0.0f, kAlgorithmMmTolerance), "spin: y should stay 0");

    Report_NoteFloat1("spin theta", pose.theta);

    return ok;
}

bool Test_Algorithm(void)
{
    bool ok = true;

    ok &= CheckInverseForward();
    ok &= CheckRoundTrip();
    ok &= CheckOdometerStraight();
    ok &= CheckOdometerSpin();

    return ok;
}
