/**
 * @file    radar_board.hpp
 * @brief   雷达串口的板级事实：USART6（PC6/PC7）、DMA2 流与中断号。
 *
 * 改板子只改本文件与 radar_board.cpp，Application / Algorithm 不动。
 * 不接雷达时把 CMakeLists.txt 的 RADAR_ENABLE 保持 OFF，这些代码仍会编译，
 * 但不会进 App_Init() 的装配流程。
 */

#ifndef __RADAR_BOARD_HPP
#define __RADAR_BOARD_HPP

#include <cstdint>

#include "bsp_radar_uart.hpp"

/** 雷达端口实例，供 app_runtime.cpp 注入 RadarClient。 */
extern RadarUartPort g_radar_port;

/**
 * @brief 配置 USART6 + DMA2 循环接收、普通发送，并绑定中断。
 * @return 全部初始化成功返回 true
 * @note 幂等：重复调用会重新初始化外设，正常只在 App_Init() 调一次。
 */
bool RadarBoard_Init(void);

/** 雷达端口是否完成板级装配。 */
bool RadarBoard_IsReady(void);

#endif // __RADAR_BOARD_HPP
