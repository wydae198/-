/**
 * @file    board.cpp
 * @brief   板级实例的定义与初始化。全工程唯一碰 CubeMX 外设头的地方。
 *
 * 这个文件是数据表，不是逻辑：只有对象定义、标定常量和 Init 转发，
 * 没有分支、没有状态机、没有算法。
 */

#include "board.hpp"

#include "usart.h"
#include "tim.h"

/* ============================ 板级标定 ============================ */

/** 轮子一圈的编码器计数 = 线数 × 4 倍频 × 减速比。 */
constexpr float kEncoderCountsPerRev = 11.0f * 4.0f * 30.0f;

/** 转速一阶低通系数，越大越跟手、越小越平滑。 */
constexpr float kEncoderLpfAlpha = 0.3f;

/** 步进驱动器细分：200 步 × 16 细分。 */
constexpr uint32_t kStepperStepsPerRev = 3200U;

/**
 * 定时器的计数时钟。168 MHz 主频、APB1 四分频、APB2 二分频时，
 * APB1 定时器得 84 MHz，APB2 定时器得 168 MHz。改时钟树必须同步改这两个数。
 */
constexpr uint32_t kTimApb1ClockHz = 84000000U;  /**< TIM2~TIM7、TIM12~TIM14 */
constexpr uint32_t kTimApb2ClockHz = 168000000U; /**< TIM1、TIM8~TIM11 */

/* ============================ 串口 ============================ */

Uart g_uart{&huart1};        /**< 上位机，PA9 / PA10 */
Uart g_vision_uart{nullptr}; /**< 未接线：视觉模块，待定 USART3 */
Uart g_imu_uart{nullptr};    /**< 未接线：姿态模块，待定 UART4 */

Uart* const g_uarts[kUartCount] = {&g_uart, &g_vision_uart, &g_imu_uart};

/* ============================ 底盘 ============================ */
/*
 * 行的顺序必须与 board.hpp 里的 kWheelLeftFront / RightFront / LeftBack / RightBack 一致，
 * 每行的行首注释标出了它是哪个轮子。
 *
 * Stepper 参数：脉冲定时器 / 通道 / 计数时钟 / 方向 端口 引脚 / 使能 端口 引脚 / 每圈步数
 * Encoder 参数：编码器定时器 / 每圈计数 / 低通系数
 *
 * 目前只有左前轮接了真实硬件（TIM2_CH1 出脉冲，PA4 / PA5 方向与使能，TIM3 读编码器）。
 * 其余三行的定时器是 nullptr —— 上电会在 Init() 里 HardFault。这是有意的：
 * 宁可启动就崩，也不要用假引脚骗过编译。
 */
/*------------------------------废弃------------------------------*/
Stepper g_stepper[kWheelCount] = {
    /* 左前 */ {&htim2, TIM_CHANNEL_1, kTimApb1ClockHz, GPIOA, GPIO_PIN_4, GPIOA, GPIO_PIN_5, kStepperStepsPerRev},
    /* 右前 */ {nullptr, TIM_CHANNEL_1, kTimApb1ClockHz, GPIOE, GPIO_PIN_0, GPIOE, GPIO_PIN_1, kStepperStepsPerRev},
    /* 左后 */ {nullptr, TIM_CHANNEL_1, kTimApb1ClockHz, GPIOE, GPIO_PIN_2, GPIOE, GPIO_PIN_3, kStepperStepsPerRev},
    /* 右后 */ {nullptr, TIM_CHANNEL_1, kTimApb1ClockHz, GPIOE, GPIO_PIN_4, GPIOE, GPIO_PIN_5, kStepperStepsPerRev},
};

Encoder g_encoder[kWheelCount] = {
    /* 左前 */ {&htim3, kEncoderCountsPerRev, kEncoderLpfAlpha},
    /* 右前 */ {nullptr, kEncoderCountsPerRev, kEncoderLpfAlpha},
    /* 左后 */ {nullptr, kEncoderCountsPerRev, kEncoderLpfAlpha},
    /* 右后 */ {nullptr, kEncoderCountsPerRev, kEncoderLpfAlpha},
};
/*------------------------------废弃------------------------------*/
EmmV5Stepper g_emmv5_stepper[kWheelCount] = {
    {nullptr,nullptr,0U,0U},
    {nullptr,nullptr,0U,0U},
    {nullptr,nullptr,0U,0U},
    {nullptr,nullptr,0U,0U},
};
/* ============================ 机械臂 ============================ */
/*
 * 五个关节都还没配定时器，限位开关接哪个引脚也待定。
 * 选型时注意：TIM12~TIM14 属于 APB1（84 MHz），其余通用 / 高级定时器属于 APB2
 * （168 MHz），填错计数时钟会让实际转速差一倍。
 */

Stepper g_arm_joint[kJointCount] = {
    /* 底座 */ {nullptr, TIM_CHANNEL_1, kTimApb2ClockHz, GPIOC, GPIO_PIN_0, GPIOC, GPIO_PIN_1, kStepperStepsPerRev},
    /* 大臂 */ {nullptr, TIM_CHANNEL_2, kTimApb2ClockHz, GPIOC, GPIO_PIN_2, GPIOC, GPIO_PIN_3, kStepperStepsPerRev},
    /* 小臂 */ {nullptr, TIM_CHANNEL_1, kTimApb2ClockHz, GPIOC, GPIO_PIN_4, GPIOC, GPIO_PIN_5, kStepperStepsPerRev},
    /* 腕   */ {nullptr, TIM_CHANNEL_2, kTimApb2ClockHz, GPIOC, GPIO_PIN_6, GPIOC, GPIO_PIN_7, kStepperStepsPerRev},
    /* 夹爪 */ {nullptr, TIM_CHANNEL_1, kTimApb2ClockHz, GPIOD, GPIO_PIN_0, GPIOD, GPIO_PIN_1, kStepperStepsPerRev},
};

DigitalIn g_arm_limit[kJointCount] = {
    /* 底座 */ {GPIOD, GPIO_PIN_2, true},
    /* 大臂 */ {GPIOD, GPIO_PIN_3, true},
    /* 小臂 */ {GPIOD, GPIO_PIN_4, true},
    /* 腕   */ {GPIOD, GPIO_PIN_5, true},
    /* 夹爪 */ {GPIOD, GPIO_PIN_6, true},
};

/* ============================ 其它 ============================ */

Imu g_imu;
Display g_display;

/**
 * @brief 打开所有外设并绑定接收队列。
 *
 * 从「只有一个真实串口 + 一堆 nullptr」的状态下电，第一个 HardFault 会落在
 * g_vision_uart.Init()，这是预期的：它提示你该去 CubeMX 配外设了。
 *
 * @param cmd_queue    上位机命令队列
 * @param vision_queue 视觉数据队列
 * @param imu_queue    姿态数据队列
 */
void Board_Init(osMessageQueueId_t cmd_queue, osMessageQueueId_t vision_queue, osMessageQueueId_t imu_queue)
{
    g_uart.Init(cmd_queue);
    g_vision_uart.Init(vision_queue);
    g_imu_uart.Init(imu_queue);

    g_imu.Init(imu_queue);

    g_display.Init();
}

/**
 * @brief 串口空闲/收满回调，按句柄认回是哪一路串口再转发。
 *
 * @param huart 触发回调的串口句柄
 * @param Size  本次收到的字节数
 * @note «板上有哪几路串口» 是板级事实，所以这张表在 board.cpp 里；
 *       BSP 只提供「一帧到了」的入口，不关心总共有几个实例。
 */
extern "C" void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef* huart, uint16_t Size)
{
    for (Uart* port : g_uarts)
    {
        if (port->Handle() == huart)
        {
            port->OnRxEvent(Size);
            return;
        }
    }
}
