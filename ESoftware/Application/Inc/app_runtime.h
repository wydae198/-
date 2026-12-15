/**
 * @file    app_runtime.h
 * @brief   应用层对外的唯一入口，纯 C 接口。
 *
 * Core/Src/freertos.c 只会调这两个函数，其余全部由 app_runtime.cpp 内部的
 * 静态对象负责。这是整个工程唯一的 C → C++ 边：C 侧只看得到这两个符号，
 * 看不到任何类定义。
 */

#ifndef __APP_RUNTIME_H
#define __APP_RUNTIME_H

#ifdef __cplusplus
extern "C"
{
#endif

    /**
     * @brief 创建队列、装配硬件、初始化各层对象。
     * @note 在 osKernelStart() 之前调用一次，因此里面不能有任何阻塞等待。
     */
    void App_Init(void);

    /**
     * @brief 控制任务的循环体。
     * @note 由 CubeMX 生成的 motorTask 调用，内部自带 osDelayUntil，不会返回。
     */
    void App_ControlTaskLoop(void);

#ifdef __cplusplus
}
#endif

#endif // __APP_RUNTIME_H
