/**
 * app_turret.h - 转盘转球 + 出球控制
 *
 * 硬件：
 *   SERVO1 = PA8  (TIM1_CH1) 转盘舵机，负责把三个球孔转到颜色传感器/投球工位
 *   SERVO2 = PA11 (TIM1_CH4) 出球舵机，从底部开槽向上击打小球
 *
 * 使用流程：
 *   W3 放球等待结束 -> Turret_ScanStart() 依次扫描三个孔存颜色
 *   W13 排除法定色   -> Turret_SelectTarget(target) 查目标颜色对应孔号
 *   W14 投球等待结束 -> Turret_ThrowStart(target) 转到投球位并击打一次
 */
#ifndef APP_TURRET_H
#define APP_TURRET_H

#include <stdint.h>

void    Turret_Init(void);                  /* 上电初始化：回中位 + 出球舵机收回 */
void    Turret_Reset(void);                 /* 新一轮比赛：清空三孔颜色并回安全位 */
void    Turret_Abort(void);                 /* 中止：出球舵机立即收回，转盘慢回中位 */
void    Turret_Update20ms(void);            /* 20ms 状态机推进（由 Route 调用） */
void    Turret_ScanStart(void);             /* 开始扫描 3 个孔位颜色（非阻塞） */
uint8_t Turret_IsBusy(void);                /* 1 = 扫描/投球动作进行中 */
char    Turret_GetSlotColor(uint8_t idx);   /* 孔 0/1/2 的扫描结果：'R'/'Y'/'B'/'-' */
int8_t  Turret_SelectTarget(char target);   /* 记录目标色对应孔号，返回 0..2，找不到 -1 */
uint8_t Turret_ThrowStart(char target);     /* 开始转到目标孔并击打，成功返回 1（非阻塞） */

#endif /* APP_TURRET_H */
