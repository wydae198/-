/**
 * @file    bsp_stepper_emmv5.hpp
 * @brief   张大头 Emm42_V5.0 闭环步进驱动器的 RS485 驱动。
 *
 * 和 bsp_stepper.hpp 的分工：
 *   bsp_stepper.hpp  MCU 自己翻 STEP 引脚发脉冲，开环，位置靠上层数脉冲；
 *   本类             把「转多快 / 走几步」当命令发给驱动器，闭环由驱动器自己做。
 *
 * 命令格式（说明书 6.2.1，默认校验方式）：
 *   [地址][功能码][数据…][0x6B]
 * 校验默认 0x6B，即每条命令的最后一个字节恒为 0x6B。
 *
 * 多机：一条差分总线上挂多台驱动器，靠地址字节选人。所以九个实例可以共用
 * 同一个串口和同一个方向脚，每个实例只记住自己的地址。总线是半双工的，
 * 发送期间拉高 DE 独占总线，发完立刻放开（见 Send()）。
 *
 * @warning 上电后必须先 Enable(true)。没使能时驱动器拒绝一切运动命令，
 *          只回一个 0xE2 错误码，电机不动也不报错。
 * @warning 驱动器默认 Response = Receive，每条命令都会回一帧。本驱动不读应答，
 *          多机总线上必须把 Response 设成 None：两台同时应答会把总线拉成短路。
 * @warning 加速度档位 acc = 0 表示不使用曲线加减速。非 0 时每 (256 - acc) × 50 us
 *          升 1 RPM，例如 acc = 10 时每 12.3 ms 加 1 RPM。
 */

#ifndef __BSP_STEPPER_EMMV5_HPP
#define __BSP_STEPPER_EMMV5_HPP

#include "stm32f4xx_hal.h"

/**
 * @brief 一台 Emm42_V5.0 驱动器：一个地址 + 它挂在哪条 RS485 总线上。
 *
 * 多台电机就是多个实例，各自带不同的地址，共用同一个串口和方向脚。
 */
class EmmV5Stepper
{
public:
    /**
     * @brief 构造，只保存参数，不碰总线。
     * @param huart   总线所在的串口，波特率必须和驱动器的 UartBaud 一致
     * @param de_port 收发器方向脚所在端口
     * @param de_pin  方向脚：高电平发送，低电平接收
     * @param address 驱动器地址，1~255。出厂默认 1，多机总线必须逐个改开
     * @note 构造时不发送任何命令：全局对象在 main() 之前构造，那时串口还没初始化。
     *       第一个动作是 Init()。
     */
    EmmV5Stepper(UART_HandleTypeDef* huart, GPIO_TypeDef* de_port, uint16_t de_pin,
                 uint8_t address);

    /**
     * @brief 上电先失能，等上层发命令。
     * @note 驱动器 En 端口默认是 Hold（一直使能），整机通电瞬间没有人给目标，
     *       电机就会锁轴。这里主动失能一次，和 bsp_stepper.hpp 的 Init() 行为一致。
     *       调用前总线必须已经就绪：串口已初始化，多机总线上还得先给每台驱动器
     *       设好不同的地址。
     */
    void Init(void);

    /**
     * @brief 使能 / 失能（功能码 0xF3）。
     * @param on true 为使能，false 为失能（此时电机不再保持力矩）
     */
    void Enable(bool on);

    /**
     * @brief 速度模式（功能码 0xF6）：按给定转速持续转动。
     * @param rpm       有符号转速，正为正向、负为反向、0 为停转，单位 rev/min（电机轴）
     * @param wait_sync true 时驱动器先记下这条命令不动作，等 SyncStart() 再一起启动
     * @note 加速度固定为「直起直停」（acc = 0）。需要斜坡时由上层给，
     *       因为上层才知道这一拍允许走多快。
     */
    void SetSpeed(float rpm, bool wait_sync = false);

    /** @brief 停转，等价于 SetSpeed(0)。 */
    void Stop(void) { SetSpeed(0.0f); }

    /**
     * @brief 位置模式（功能码 0xFD）：走给定脉冲数。
     * @param pulses    脉冲数（细分后的步数），正负表示方向
     * @param rpm       运行转速，单位 rev/min（电机轴），取绝对值
     * @param accel     加速度档位 0~255，0 为直起直停，数值越大加速越慢
     * @param absolute  true 为绝对位置（相对驱动器零点），false 为相对当前位置
     * @param wait_sync true 时等 SyncStart() 再一起启动
     */
    void SetPosition(int32_t pulses, float rpm, uint8_t accel, bool absolute,
                     bool wait_sync = false);

    /**
     * @brief 立即停止（功能码 0xFE）：紧急刹车，速度模式和位置模式都能打断。
     * @param wait_sync true 时等 SyncStart() 再一起停
     */
    void EmergencyStop(bool wait_sync = false);

    /**
     * @brief 让总线上所有 wait_sync 的命令同时开始执行（功能码 0xFF）。
     *
     * 发到广播地址 0，所以本机地址无关紧要。
     */
    void SyncStart(void);

    /** @brief 把当前位置清零（功能码 0x0A），之后的位置模式以这里为原点。 */
    void ClearPosition(void);

    /**
     * @brief 解除堵转保护（功能码 0x0E）。
     * @note 驱动器堵转后会锁死并拒绝运动指令，必须发一次本命令才恢复。
     */
    void ReleaseStall(void);

    /** @brief 回读最近一次下发的目标转速，不是驱动器实测的转速。 */
    float GetTargetRpm(void) const { return target_rpm_; }

private:
    /**
     * @brief 前面补上地址字节，再送上 RS485 总线。
     * @param payload [功能码][数据…][校验 0x6B]，不含地址
     * @param size    长度
     */
    void Send(const uint8_t* payload, uint16_t size);

    UART_HandleTypeDef* huart_; /**< 总线所在的串口 */
    GPIO_TypeDef* de_port_;     /**< 方向脚所在端口 */
    uint16_t de_pin_;           /**< 方向脚 */
    uint8_t address_;           /**< 驱动器地址 */
    float target_rpm_ = 0.0f;   /**< 最近一次下发的目标转速，rev/min（电机轴） */
};

#endif // __BSP_STEPPER_EMMV5_HPP
