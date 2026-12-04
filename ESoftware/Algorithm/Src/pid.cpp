/**
 * @file    pid.cpp
 * @brief   PID 控制器的两种实现。
 */

#include "pid.hpp"

/**
 * @brief 把值限制在 ±limit 内。
 *
 * 写成函数是因为「对称限幅」在积分、输出、增量输出三处各出现一次，
 * 展开成两行比较会把它夹在算式中间，读不出这是个限幅。
 *
 * @param value 待限幅的值
 * @param limit 正的上限，下限自动取 -limit
 * @return 限幅后的值
 */
static float ClampSymmetric(float value, float limit)
{
    return (value > limit) ? limit : ((value < -limit) ? -limit : value);
}

/**
 * @brief 构造并设定全部参数，历史状态清零。
 *
 * @param kp             比例增益
 * @param ki             积分增益，1/s
 * @param kd             微分增益，s
 * @param output_limit   输出绝对值上限
 * @param integral_limit 积分项绝对值上限
 * @param mode           计算方式
 */
PID::PID(float kp, float ki, float kd, float output_limit, float integral_limit, Mode mode)
    : kp_(kp),
      ki_(ki),
      kd_(kd),
      output_limit_(output_limit),
      integral_limit_(integral_limit),
      mode_(mode),
      integral_(0.0f),
      output_prev_(0.0f),
      error_prev1_(0.0f),
      error_prev2_(0.0f)
{
}

/**
 * @brief 清空全部历史状态。
 */
void PID::Reset(void)
{
    integral_ = 0.0f;
    output_prev_ = 0.0f;
    error_prev1_ = 0.0f;
    error_prev2_ = 0.0f;
}

/**
 * @brief 运行时改增益。
 *
 * @param kp 比例增益
 * @param ki 积分增益
 * @param kd 微分增益
 */
void PID::SetParams(float kp, float ki, float kd)
{
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
}

/**
 * @brief 切换计算方式，方式真的变了才清历史。
 *
 * @param mode 目标方式
 */
void PID::SetMode(Mode mode)
{
    if (mode != mode_)
    {
        mode_ = mode;
        Reset();
    }
}

/**
 * @brief 推进一拍，按当前方式分派。
 *
 * @param target  目标值
 * @param current 当前值
 * @param dt_s    拍间隔，秒
 * @return 限幅后的控制量
 */
float PID::Calculate(float target, float current, float dt_s)
{
    const float error = target - current;

    return (mode_ == Mode::Incremental) ? CalculateIncremental(error, dt_s) : CalculatePositional(error, dt_s);
}

/**
 * @brief 位置式：输出的是控制量的绝对值。
 *
 * 积分先累加再限幅，防止长时间饱和后「回不来」。
 *
 * @param error 本拍误差
 * @param dt_s  拍间隔，秒
 * @return 限幅后的控制量
 */
float PID::CalculatePositional(float error, float dt_s)
{
    integral_ += error * dt_s;
    integral_ = ClampSymmetric(integral_, integral_limit_);

    const float derivative = (error - error_prev1_) / dt_s;

    const float raw = (kp_ * error) + (ki_ * integral_) + (kd_ * derivative);
    const float output = ClampSymmetric(raw, output_limit_);

    error_prev1_ = error;
    return output;
}

/**
 * @brief 增量式：输出的是累加后的 u[k]。
 *
 * Δu = Kp*(e - e1) + Ki*e*dt + Kd*(e - 2*e1 + e2)/dt
 * u[k] = u[k-1] + Δu
 *
 * 没有显式积分项，抗饱和完全依靠 output_prev_ 的钳位：
 * 输出到边界后继续同向累加会被丢掉，反向时立刻生效。
 *
 * @param error 本拍误差
 * @param dt_s  拍间隔，秒
 * @return 限幅后的控制量
 */
float PID::CalculateIncremental(float error, float dt_s)
{
    const float delta = (kp_ * (error - error_prev1_)) + (ki_ * error * dt_s) +
                        (kd_ * (error - (2.0f * error_prev1_) + error_prev2_) / dt_s);

    output_prev_ = ClampSymmetric(output_prev_ + delta, output_limit_);

    error_prev2_ = error_prev1_;
    error_prev1_ = error;

    return output_prev_;
}
