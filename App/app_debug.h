/**
 * app_debug.h - 调试串口输出（USART1 PA9/PA10, 115200 8N1）
 * 仅限主循环调用；Keil 需勾选 Use MicroLIB（fputc 重定向）
 */
#ifndef APP_DEBUG_H
#define APP_DEBUG_H

#include <stdint.h>

void Debug_Init(void);
void Debug_Printf(const char *fmt, ...);
void Debug_PrintStatus(void);   /* 周期性打印状态/偏差/速度/距离 */

#endif /* APP_DEBUG_H */
