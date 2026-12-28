/**
 * app_line.h - 五路 PID 循迹 + 超声波避障（RUN 状态行为）
 */
#ifndef APP_LINE_H
#define APP_LINE_H

#include <stdint.h>

void    Line_Init(void);
void    Line_Start(void);          /* 进入循迹（清 PID/避障状态） */
void    Line_Stop(void);           /* 停车 */
void    Line_Update20ms(void);     /* 20ms 调用：循迹 PID 或避障流程 */
void    Line_Poll100ms(void);      /* 100ms 调用：采样超声波（阻塞≤30ms） */
uint8_t Line_IsAvoiding(void);     /* 1 = 正在执行避障流程 */
float   Line_GetSonarCM(void);     /* 最近一次测距，0=无效 */
uint32_t Line_GetSonarSeq(void);   /* 超声波采样序号，每次 100ms 测距后 +1 */
char    Line_NavPhaseChar(void);   /* 导航相位 F/G/W/T/R（OLED 调试） */

#endif /* APP_LINE_H */
