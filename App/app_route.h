/**
 * app_route.h - 比赛航线执行器（正交航点 W0~W16 + 分支 A/B）
 * 依据 code_artifact.md §4 航点表：转角(±90/0) -> 走位 -> 到点动作。
 */
#ifndef APP_ROUTE_H
#define APP_ROUTE_H

#include <stdint.h>

void    Route_Start(void);            /* 从 W0 开始执行主线 */
void    Route_Update20ms(void);       /* 20ms 调用（内部推进 Motion/Servo） */
uint8_t Route_IsDone(void);           /* 1 = 全程跑完 */
void    Route_Abort(void);            /* 停车、关风机、停扫 */
char    Route_GetTargetBall(void);    /* 排除法目标球色 'R'/'Y'/'B'/'-' */
char    Route_GetPickedBall(void);    /* W3 实测球色 'R'/'Y'/'B'/'-' */
uint8_t Route_GetFirePointMask(void); /* 已检测到火源点位：bit0=P1..bit3=P4, bit4=P5 */

#endif /* APP_ROUTE_H */
