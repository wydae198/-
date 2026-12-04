/**
 * @file    pid.hpp
 * @brief   PID 控制器：位置式与增量式两种实现，纯算法无硬件依赖。
 *
 *   位置式：u[k] = Kp*e + Ki*∫e dt + Kd*de/dt                输出绝对值
 *   增量式：Δu  = Kp*(e-e1) + Ki*e*dt + Kd*(e-2e1+e2)/dt      累加到 u[k-1]
 *
 * 两种模式的 Kp/Ki/Kd 量纲一致（Ki 为 1/s，Kd 为 s），参数可以通用。
 *
 * @note 本类当前未接入控制回路：底盘与机械臂都用开环步进电机，没有需要
 *       闭环的速度量。保留它是为了以后用编码器做失步校正时直接可用。
 */

#ifndef __PID_HPP
#define __PID_HPP

/**
 * @brief 可在线调参的 PID 控制器。
 *
 * 无状态依赖、无 I/O，可以在上位机上单独跑单元测试。
 */
class PID
{
public:
    /**
     * @brief 计算方式。
     */
    enum class Mode
    {
        Positional,  /**< 带积分限幅，适合对输出绝对值有明确要求的场合 */
        Incremental, /**< 只累加增量，天然抗积分饱和，目标切换无冲击 */
    };

    /**
     * @param kp             比例增益
     * @param ki             积分增益，量纲 1/s
     * @param kd             微分增益，量纲 s
     * @param output_limit   输出绝对值上限，与输出的物理量同量纲
     * @param integral_limit 积分项绝对值上限，仅位置式使用
     * @param mode           计算方式，默认位置式
     */
    PID(float kp, float ki, float kd, float output_limit, float integral_limit, Mode mode = Mode::Positional);

    /**
     * @brief 推进一拍并返回控制量。
     * @param target  目标值
     * @param current 当前值，与 target 同量纲
     * @param dt_s    距上一拍的间隔，秒
     * @return 控制量，已按 output_limit 限幅
     */
    float Calculate(float target, float current, float dt_s);

    /** @brief 清空全部历史状态（积分、历史误差、上次输出）。 */
    void Reset(void);

    /**
     * @brief 运行时改增益，不必重新编译。
     * @param kp 比例增益
     * @param ki 积分增益
     * @param kd 微分增益
     */
    void SetParams(float kp, float ki, float kd);

    /** @brief 回读比例增益。 */
    float Kp(void) const { return kp_; }

    /** @brief 回读积分增益。 */
    float Ki(void) const { return ki_; }

    /** @brief 回读微分增益。 */
    float Kd(void) const { return kd_; }

    /**
     * @brief 切换计算方式。
     * @param mode 目标方式
     * @note 方式真的变了才会 Reset，避免两种实现的历史互相污染。
     */
    void SetMode(Mode mode);

private:
    /**
     * @brief 位置式一步。
     * @param error 本拍误差 = target - current
     * @param dt_s  拍间隔，秒
     * @return 限幅后的控制量
     */
    float CalculatePositional(float error, float dt_s);

    /**
     * @brief 增量式一步。
     * @param error 本拍误差 = target - current
     * @param dt_s  拍间隔，秒
     * @return 限幅后的控制量（累加结果）
     */
    float CalculateIncremental(float error, float dt_s);

    float kp_; /**< 比例增益 */
    float ki_; /**< 积分增益，1/s */
    float kd_; /**< 微分增益，s */

    float output_limit_;   /**< 输出限幅 */
    float integral_limit_; /**< 积分限幅，仅位置式使用 */

    Mode mode_; /**< 当前计算方式 */

    float integral_;    /**< 位置式：积分累计 */
    float output_prev_; /**< 增量式：u[k-1] */
    float error_prev1_; /**< 两式共用：e[k-1] */
    float error_prev2_; /**< 增量式：e[k-2] */
};

#endif // __PID_HPP
