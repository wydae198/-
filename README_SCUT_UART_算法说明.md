# SCUT-RobotLab UART 驱动算法说明

> 来源：华南理工大学机器人实验室（SCUT-RobotLab）官方中间件库 SRML
> 仓库：https://github.com/scutrobotlab/srml
> 提取文件：drv_uart.c / drv_uart.h（串口驱动）、serial_line_ip.cpp / serial_line_ip.h（SLIP 组帧协议）

---

## 这套代码在解决什么问题

你们五队的收包方式，几乎都是「DMA 收满固定 9 字节 → 进中断回调」。问题是：**一帧必须恰好 9 字节，多一个少一个都不行**。

SCUT 这套用了一个更通用的思路——**DMA + IDLE（空闲）中断收不定长帧**：不规定一帧多长，而是靠「总线空闲」来判断一帧结束了。

## 核心机制：IDLE 空闲中断

串口线上一旦**连续一段时间没有新数据**，硬件就触发一次 IDLE 中断，意思是「这一帧收完了」。

```
数据来 → DMA 自动往 rx_buffer 里填 → 数据停（总线空闲）→ IDLE 中断 → 算出收了几个字节 → 回调给上层
```

关键三行（都在 `drv_uart.c` 里）：

```c
// 1. 初始化时：开 DMA 接收 + 使能 IDLE 中断
__HAL_UART_ENABLE_IT(huart, UART_IT_IDLE);
HAL_UART_Receive_DMA(huart, Rxbuffer, length);

// 2. 中断里算出「实际收到了几个字节」
usart_rx_num = rx_buffer_size - DMA->NDTR;   // 总数 - 还剩下 = 已收到

// 3. 把收到的字节数交给用户回调
call_back_f(rx_buffer, usart_rx_num);
```

`NDTR` 是 DMA 的「剩余待传计数器」。比如 buffer 开 128 字节，DMA 收到 12 字节就空闲了，那 `NDTR = 128 - 12 = 116`，于是 `usart_rx_num = 128 - 116 = 12`，就精确知道这一帧 12 字节。

## 这套代码的封装亮点（对比你们五队）

| 维度 | 五队的写法 | SCUT 的写法 |
| --- | --- | --- |
| 帧长 | 定死 9 字节 | 不定长，靠 IDLE 判断 |
| 回调 | 每个串口手写一套 | 统一 `usart_manage_obj_t` 结构体管理 |
| 回调函数 | 写死在中断里 | 函数指针，运行时可换 |
| 发送 | 直接 `HAL_UART_Transmit` | 封成 `Uart1_Transmit`...`Uart6_Transmit` |

### 关键结构体：`usart_manage_obj_t`

```c
typedef struct {
    UART_HandleTypeDef *uart_h;    // 是哪个串口
    uint16_t rx_buffer_size;       // 缓冲多大
    uint8_t *rx_buffer;            // 缓冲在哪
    usart_call_back call_back_f;   // 收到数据调谁（函数指针）
} usart_manage_obj_t;
```

这就是你之前学的「句柄化」——把「串口 + 缓冲 + 回调」打包成一个对象，6 个串口就是 6 个这样的对象（`usart1_manage_obj` 到 `usart6_manage_obj`）。这比你们 main.c 里 `uart2_rx_buf`、`uart2_rx_ready` 散落一地的写法干净得多。

## 怎么用（三个步骤）

```c
// ① 初始化：告诉它「哪个串口 + 缓冲放哪 + 收到后调谁」
Uart_Init(&huart2, my_rx_buf, 128, My_Callback);

// ② 在 stm32f4xx_it.c 的 USART2_IRQHandler 里加一句
Uart_Receive_Handler(&usart2_manage_obj);

// ③ 你的回调：收到一帧（不定长）就进来，len 是这一帧的长度
uint32_t My_Callback(uint8_t *buf, uint16_t len) {
    // buf 里是这一帧的数据，len 是长度
    return 0;
}
```

## 第二个文件：SLIP 组帧协议（serial_line_ip）

`drv_uart.c` 只负责「收字节」，不负责「这一帧是什么意思」。SCUT 额外提供了一个叫 **SLIP**（Serial Line IP，RFC-1055）的组帧协议，用来把「一包数据」用特殊字符包起来：

- `END = 0xC0`：一帧的结束标志
- `ESC = 0xDB`：转义符，数据里如果出现 END/ESC 就转义，避免误判帧边界

作用：**透明传输**——数据里哪怕恰好出现 `0xC0`，也不会被当成帧结束。这比你们用固定 `0x66`/`0x77` 帧头帧尾更严谨。

```c
// Pack：把一包数据打上 END 帧界 + 转义
std::vector<uint8_t> sdu = SerialLineIP::Pack(payload, len);
// Unpack：把收到的一帧还原成原始数据
std::vector<uint8_t> pdu = SerialLineIP::Unpack(sdu, sdu_len);
```

## 推荐的学习顺序

1. 先看 `drv_uart.c` 的 `Uart_Init()` 和 `Uart_Rx_Idle_Callback()`——这是「IDLE 收不定长」的核心
2. 再看 `usart_manage_obj_t` 结构体——这是「句柄化」的好范例
3. 最后看 `serial_line_ip.cpp` 的 `Pack`/`Unpack`——这是「透明传输」的标准做法

## 备注

- 这套驱动**依赖 STM32 HAL 库**，不是独立可编译的，要放进 STM32CubeMX 工程里配合使用。
- `drv_uart.h` 里 `#include <stm32f4xx_hal.h>` 那几段是条件编译，F1/F4/H7 都能用。
- 视频截图里的 `drv_uart.h` 是中科大 RoboWalker 战队**仿照**这套流程写的，本目录放的是 SCUT-RobotLab 的**原版**。
