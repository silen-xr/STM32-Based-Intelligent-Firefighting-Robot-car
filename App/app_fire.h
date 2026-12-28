/**
 * app_fire.h - 火焰确认 + 点位级单次记录/报警
 *
 * 规则（对应需求"一个点位的火只记录一次、蜂鸣器只响一次"）：
 *   1. 启动过程（报警使能=1）：记录/报警只发生在检测点位窗口内
 *      （Fire_PointBegin ~ Fire_PointDone，由 app_route 到点检测动作打开），
 *      每个窗口只在首次确认有火时记录一次、响一次（3 短声），之后锁存；
 *      火焰闪烁、短暂消失复燃、四路传感器反复触发都不会再记录再响。
 *   2. 待机测试模式（报警使能=2）：每次新确认都响（调阈值用），
 *      火焰消失超过 FIRE_CLEAR_MS 视为熄灭后重新武装。
 *   3. Fire_PointDone() 关窗，出点位后余火不再触发；重新开始比赛用 Fire_Reset()。
 */
#ifndef APP_FIRE_H
#define APP_FIRE_H

#include <stdint.h>

void    Fire_Init(void);
void    Fire_Poll20ms(void);       /* 20ms 调用：去抖确认 + 报警锁存 */
void    Fire_SetAlarmEnable(uint8_t en); /* 0=只检测不报警（待机用），1=正常报警，2=待机测试模式（每次新确认都响、不计数） */
uint8_t Fire_IsFire(void);         /* 1 = 确认有火（去抖后） */
int8_t  Fire_GetDirection(void);   /* 透传火焰方向，无火 99 */
void    Fire_PointBegin(void);     /* 进入检测点位：开窗+武装（本点位只记录/报警一次） */
void    Fire_PointDone(void);      /* 点位处理完毕：关窗，余火不再触发 */
void    Fire_Reset(void);          /* 全部复位（重新开始比赛时用） */
uint8_t Fire_GetAlarmCount(void);  /* 已报警点位数 0~4 */
void    Fire_ForceAlarm(void);     /* 固定火源点（P5）强制报警一次：计入 FIRE_ALARM_MAX，不依赖传感器窗口 */

#endif /* APP_FIRE_H */
