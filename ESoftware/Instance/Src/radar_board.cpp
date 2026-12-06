/**
 * @file    radar_board.cpp
 * @brief   USART6 雷达口的板级装配：GPIO、DMA、NVIC 与 HAL 中断分发。
 *
 * 这里刻意不改 CubeMX 生成的 usart.c / dma.c / stm32f4xx_it.c：
 *   - USART6 的 GPIO / DMA / NVIC 在本文件里直接初始化：generated 的
 *     HAL_UART_MspInit() 只认 USART1，对本端口是空操作；本工程也没开
 *     USE_HAL_UART_REGISTER_CALLBACKS，不能用注册回调那条路；
 *   - 三个 IRQHandler 只在 RADAR_ENABLE=1 时参与链接，不会和 CubeMX 重生成冲突。
 *
 * 引脚：PC6 = USART6_TX（接雷达 RX），PC7 = USART6_RX（接雷达 TX）。
 * 电平：3.3V TTL 共地；雷达 PA9 开漏，接收线只接一个 4.7kΩ 上拉到 3.3V。
 */

#include "radar_board.hpp"

#include "stm32f4xx_hal.h"

/* ============================ 板级句柄 ============================ */

UART_HandleTypeDef g_huart_radar{};
DMA_HandleTypeDef g_hdma_radar_rx{};
DMA_HandleTypeDef g_hdma_radar_tx{};

RadarUartPort g_radar_port{&g_huart_radar, &g_hdma_radar_rx, &g_hdma_radar_tx};

/* ============================ MspInit ============================ */

/**
 * @brief USART6 专用的 GPIO / DMA / NVIC 初始化。
 *
 * RX 用 DMA2_Stream1 / Channel5 循环模式，TX 用 DMA2_Stream6 / Channel5
 * 普通模式；两者都与 USART1 的 Stream2 / Stream7 不冲突。
 *
 * @param huart 正在初始化的 UART 句柄
 */
static void RadarMspInit(UART_HandleTypeDef* huart)
{
    if (huart != &g_huart_radar)
    {
        return;
    }

    __HAL_RCC_USART6_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {};
    gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF8_USART6;
    HAL_GPIO_Init(GPIOC, &gpio);

    g_hdma_radar_rx.Instance = DMA2_Stream1;
    g_hdma_radar_rx.Init.Channel = DMA_CHANNEL_5;
    g_hdma_radar_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
    g_hdma_radar_rx.Init.PeriphInc = DMA_PINC_DISABLE;
    g_hdma_radar_rx.Init.MemInc = DMA_MINC_ENABLE;
    g_hdma_radar_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    g_hdma_radar_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    g_hdma_radar_rx.Init.Mode = DMA_CIRCULAR;
    g_hdma_radar_rx.Init.Priority = DMA_PRIORITY_LOW;
    g_hdma_radar_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&g_hdma_radar_rx) != HAL_OK)
    {
        return;
    }
    __HAL_LINKDMA(huart, hdmarx, g_hdma_radar_rx);

    g_hdma_radar_tx.Instance = DMA2_Stream6;
    g_hdma_radar_tx.Init.Channel = DMA_CHANNEL_5;
    g_hdma_radar_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
    g_hdma_radar_tx.Init.PeriphInc = DMA_PINC_DISABLE;
    g_hdma_radar_tx.Init.MemInc = DMA_MINC_ENABLE;
    g_hdma_radar_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    g_hdma_radar_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    g_hdma_radar_tx.Init.Mode = DMA_NORMAL;
    g_hdma_radar_tx.Init.Priority = DMA_PRIORITY_LOW;
    g_hdma_radar_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&g_hdma_radar_tx) != HAL_OK)
    {
        return;
    }
    __HAL_LINKDMA(huart, hdmatx, g_hdma_radar_tx);

    /* FreeRTOS 要求 ISR 优先级不低于 configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY。 */
    HAL_NVIC_SetPriority(DMA2_Stream1_IRQn, 5U, 0U);
    HAL_NVIC_EnableIRQ(DMA2_Stream1_IRQn);
    HAL_NVIC_SetPriority(DMA2_Stream6_IRQn, 5U, 0U);
    HAL_NVIC_EnableIRQ(DMA2_Stream6_IRQn);
    HAL_NVIC_SetPriority(USART6_IRQn, 5U, 0U);
    HAL_NVIC_EnableIRQ(USART6_IRQn);
}

/**
 * @brief 初始化 USART6 并装配端口。
 */
bool RadarBoard_Init(void)
{
    if (!g_radar_port.IsReady())
    {
        return false;
    }

    g_huart_radar.Instance = USART6;
    g_huart_radar.Init.BaudRate = kRadarUartBaudRate;
    g_huart_radar.Init.WordLength = UART_WORDLENGTH_8B;
    g_huart_radar.Init.StopBits = UART_STOPBITS_1;
    g_huart_radar.Init.Parity = UART_PARITY_NONE;
    g_huart_radar.Init.Mode = UART_MODE_TX_RX;
    g_huart_radar.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    g_huart_radar.Init.OverSampling = UART_OVERSAMPLING_16;

    /* HAL_UART_Init() 会调用 generated 的 HAL_UART_MspInit()，它不认 USART6；
     * 这里先手动把时钟 / 引脚 / DMA / NVIC 配好，再交给 HAL 初始化串口本体。 */
    RadarMspInit(&g_huart_radar);

    return HAL_UART_Init(&g_huart_radar) == HAL_OK;
}

/**
 * @brief 端口是否可用。
 */
bool RadarBoard_IsReady(void)
{
    return g_radar_port.IsReady() && (g_huart_radar.Instance == USART6);
}

/* ============================ 中断分发 ============================ */

/**
 * @brief 发送完成：只通知组合根，不改客户端状态。
 */
extern "C" void HAL_UART_TxCpltCallback(UART_HandleTypeDef* huart)
{
    if (huart == &g_huart_radar)
    {
        g_radar_port.OnTransmitComplete();
    }
}

/**
 * @brief 串口错误：记录错误码并通知组合根。
 */
extern "C" void HAL_UART_ErrorCallback(UART_HandleTypeDef* huart)
{
    if (huart == &g_huart_radar)
    {
        g_radar_port.OnError(huart->ErrorCode);
    }
}

/**
 * @brief DMA2 Stream1：雷达接收。
 */
extern "C" void DMA2_Stream1_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&g_hdma_radar_rx);
}

/**
 * @brief DMA2 Stream6：雷达发送。
 */
extern "C" void DMA2_Stream6_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&g_hdma_radar_tx);
}

/**
 * @brief USART6 中断入口。
 */
extern "C" void USART6_IRQHandler(void)
{
    HAL_UART_IRQHandler(&g_huart_radar);
}
