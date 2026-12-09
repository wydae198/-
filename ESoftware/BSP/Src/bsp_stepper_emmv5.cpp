/**
 * @file    bsp_stepper_emmv5.cpp
 * @brief   Emm42_V5.0 命令的组帧，以及 RS485 的发送时序。
 *
 * 一条命令的构成：[地址][功能码][数据…][0x6B]。地址由 Send() 补在最前面，
 * 组命令的函数只关心功能码之后的部分。
 */

#include "bsp_stepper_emmv5.hpp"

/* 功能码，取自说明书 6.3「通讯控制命令列表」 */
constexpr uint8_t kFuncEnable = 0xF3U;
constexpr uint8_t kFuncSpeed = 0xF6U;
constexpr uint8_t kFuncPosition = 0xFDU;
constexpr uint8_t kFuncStop = 0xFEU;
constexpr uint8_t kFuncSync = 0xFFU;
constexpr uint8_t kFuncClearPosition = 0x0AU;
constexpr uint8_t kFuncReleaseStall = 0x0EU;

/* 功能码之后固定跟着的子功能字节，说明书里用来防止误触发 */
constexpr uint8_t kEnableSubCode = 0xABU;
constexpr uint8_t kStopSubCode = 0x98U;
constexpr uint8_t kSyncSubCode = 0x66U;
constexpr uint8_t kClearPositionSubCode = 0x6DU;
constexpr uint8_t kReleaseStallSubCode = 0x52U;

constexpr uint8_t kFrameEnd = 0x6BU;    /**< 默认校验方式：帧尾固定 0x6B */
constexpr uint8_t kDirPositive = 0x00U; /**< 方向位：正转 */
constexpr uint8_t kDirNegative = 0x01U; /**< 方向位：反转 */
constexpr uint8_t kSyncOff = 0x00U;     /**< 同步标志：本机立即执行 */
constexpr uint8_t kSyncOn = 0x01U;      /**< 同步标志：等 SyncStart() */
constexpr uint8_t kAccelDirect = 0x00U; /**< 速度模式的加速度：直起直停 */

/* 位置模式命令最长：12 字节 payload + 1 字节地址 */
constexpr uint16_t kMaxFrameBytes = 13U;

/* RS485 一帧最长 13 字节，115200 下约 1.13 ms，给八倍余量 */
constexpr uint32_t kRs485TxTimeoutMs = 10U;

/**
 * @brief 转速取绝对值并四舍五入成驱动器用的整数转速。
 * @param rpm 有符号转速，rev/min（电机轴）
 * @return 无符号转速。驱动器默认 1 RPM 为一个单位；
 *         若打开了 S_Vel_IS（输入速度缩小 10 倍），同一个数就表示 0.1 RPM
 */
static uint16_t SpeedToUnit(float rpm)
{
    return static_cast<uint16_t>((rpm > 0.0f) ? (rpm + 0.5f) : (-rpm + 0.5f));
}

/**
 * @brief 把同步标志转成帧里的一个字节。
 * @param wait_sync true 表示等 SyncStart()
 * @return 帧里的同步标志字节
 */
static uint8_t SyncByte(bool wait_sync)
{
    return wait_sync ? kSyncOn : kSyncOff;
}

/**
 * @brief 构造，只保存参数，不碰总线。
 * @param huart   总线所在的串口
 * @param de_port 收发器方向脚所在端口
 * @param de_pin  方向脚
 * @param address 驱动器地址
 */
EmmV5Stepper::EmmV5Stepper(UART_HandleTypeDef* huart, GPIO_TypeDef* de_port, uint16_t de_pin,
                           uint8_t address)
    : huart_(huart),
      de_port_(de_port),
      de_pin_(de_pin),
      address_(address)
{
}

/**
 * @brief 上电先失能一次，避免驱动器锁轴。
 */
void EmmV5Stepper::Init(void)
{
    Enable(false);
}

/**
 * @brief 使能 / 失能。
 * @param on true 为使能
 */
void EmmV5Stepper::Enable(bool on)
{
    const uint8_t payload[5] = {
        kFuncEnable, kEnableSubCode, static_cast<uint8_t>(on ? 0x01U : 0x00U), kSyncOff, kFrameEnd,
    };

    Send(payload, sizeof(payload));
}

/**
 * @brief 速度模式：下发方向和转速。
 * @param rpm       有符号转速，rev/min（电机轴）
 * @param wait_sync true 时等 SyncStart()
 */
void EmmV5Stepper::SetSpeed(float rpm, bool wait_sync)
{
    target_rpm_ = rpm;

    const bool forward = (rpm >= 0.0f);
    const uint16_t speed = SpeedToUnit(rpm);

    const uint8_t payload[7] = {
        kFuncSpeed,
        static_cast<uint8_t>(forward ? kDirPositive : kDirNegative),
        static_cast<uint8_t>(speed >> 8U),
        static_cast<uint8_t>(speed),
        kAccelDirect,
        SyncByte(wait_sync),
        kFrameEnd,
    };

    Send(payload, sizeof(payload));
}

/**
 * @brief 位置模式：下发方向、转速、加速度与脉冲数。
 *
 * 脉冲数按 32 位大端排列，这是说明书规定的顺序，和 MCU 的小端存储无关。
 *
 * @param pulses    脉冲数，正负表示方向
 * @param rpm       运行转速，rev/min（电机轴）
 * @param accel     加速度档位 0~255
 * @param absolute  true 为绝对位置
 * @param wait_sync true 时等 SyncStart()
 */
void EmmV5Stepper::SetPosition(int32_t pulses, float rpm, uint8_t accel, bool absolute,
                               bool wait_sync)
{
    const bool forward = (pulses >= 0);
    const uint32_t magnitude =
        (forward ? static_cast<uint32_t>(pulses) : static_cast<uint32_t>(-pulses));
    const uint16_t speed = SpeedToUnit(rpm);

    const uint8_t payload[12] = {
        kFuncPosition,
        static_cast<uint8_t>(forward ? kDirPositive : kDirNegative),
        static_cast<uint8_t>(speed >> 8U),
        static_cast<uint8_t>(speed),
        accel,
        static_cast<uint8_t>(magnitude >> 24U),
        static_cast<uint8_t>(magnitude >> 16U),
        static_cast<uint8_t>(magnitude >> 8U),
        static_cast<uint8_t>(magnitude),
        static_cast<uint8_t>(absolute ? 0x01U : 0x00U),
        SyncByte(wait_sync),
        kFrameEnd,
    };

    Send(payload, sizeof(payload));
}

/**
 * @brief 立即停止：紧急刹车。
 * @param wait_sync true 时等 SyncStart()
 */
void EmmV5Stepper::EmergencyStop(bool wait_sync)
{
    const uint8_t payload[4] = {
        kFuncStop,
        kStopSubCode,
        SyncByte(wait_sync),
        kFrameEnd,
    };

    Send(payload, sizeof(payload));
}

/**
 * @brief 广播同步启动，让所有 wait_sync 的命令同时生效。
 */
void EmmV5Stepper::SyncStart(void)
{
    const uint8_t payload[3] = {
        kFuncSync,
        kSyncSubCode,
        kFrameEnd,
    };

    Send(payload, sizeof(payload));
}

/**
 * @brief 当前位置清零。
 */
void EmmV5Stepper::ClearPosition(void)
{
    const uint8_t payload[3] = {
        kFuncClearPosition,
        kClearPositionSubCode,
        kFrameEnd,
    };

    Send(payload, sizeof(payload));
}

/**
 * @brief 解除堵转保护。
 */
void EmmV5Stepper::ReleaseStall(void)
{
    const uint8_t payload[3] = {
        kFuncReleaseStall,
        kReleaseStallSubCode,
        kFrameEnd,
    };

    Send(payload, sizeof(payload));
}

/**
 * @brief RS485 发送：抢占总线 → 地址 + payload 一次发完 → 放开总线。
 *
 * HAL_UART_Transmit 返回时 UART_FLAG_TC 已经置位（最后一个停止位移出移位寄存器），
 * 所以紧接着拉低 DE 不会截断尾部字节。换成 DMA 发送就不成立，那时必须在
 * HAL_UART_TxCpltCallback 里释放，而且回调触发时同样要等 TC。
 *
 * 阻塞 1.13 ms 是有意的：半双工总线上两帧不能交叠，等这一帧彻底发完
 * 比维护一个发送队列简单，也不会出现半帧被下一帧盖掉。
 *
 * @param payload [功能码][数据…][0x6B]
 * @param size    长度
 */
void EmmV5Stepper::Send(const uint8_t* payload, uint16_t size)
{
    uint8_t frame[kMaxFrameBytes];

    frame[0] = address_;
    for (uint16_t i = 0U; i < size; ++i)
    {
        frame[i + 1U] = payload[i];
    }

    HAL_GPIO_WritePin(de_port_, de_pin_, GPIO_PIN_SET); /* 转成发送，独占总线 */

    (void)HAL_UART_Transmit(huart_, frame, static_cast<uint16_t>(size + 1U), kRs485TxTimeoutMs);

    HAL_GPIO_WritePin(de_port_, de_pin_, GPIO_PIN_RESET); /* 转回收听，放开总线 */
}
