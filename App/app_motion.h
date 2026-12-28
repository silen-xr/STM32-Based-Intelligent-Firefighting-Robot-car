/**
 * app_motion.h - 航线运动原语（编码器闭环，非阻塞）
 * Move_Forward / Move_Reverse / Turn_Left90 / Turn_Right90 的统一实现：
 *   Motion_MoveMM(mm>0 前进 / mm<0 倒车) + Motion_Turn90(+1左 / -1右)。
 * 修饰开关：flags.MOT_FLAG_TRACK = 直行叠加循迹微纠（前进/倒车均支持）；
 *           sonar_stop_mm != 0   = 前向超声达到目标距离提前停。
 */
#ifndef APP_MOTION_H
#define APP_MOTION_H

#include <stdint.h>

#define MOT_FLAG_TRACK   0x01U   /* 直行时叠加循迹微纠 */

void    Motion_MoveMM(int32_t mm, uint8_t flags, uint16_t sonar_stop_mm);
void    Motion_Turn90(int8_t dir);        /* +1=左转(逆时针) -1=右转(顺针) */
void    Motion_Turn90Counts(int8_t dir, int32_t counts); /* 指定单轮计数转向，用于单段转角标定 */
void    Motion_TurnPivotLeft90(void);     /* 左轮不动、右轮驱动绕左轮左转 90° */
void    Motion_Update20ms(void);          /* 20ms 调用 */
uint8_t Motion_IsDone(void);              /* 1 = 到位并刹稳 */
uint8_t Motion_IsActive(void);
uint8_t Motion_IsRunning(void);            /* 1 = 正在走/转（不含已停稳的 settle 阶段） */
int32_t Motion_GetRemainingCounts(void);   /* 当前运动段剩余单轮/平均计数，用于中途停顿后续走 */
void    Motion_Abort(void);               /* 立即停车 */

/* ---- 文档 §6.3 命名的 4 个原子运动原语（宏封装） ---- */
#define Move_Forward(mm)   Motion_MoveMM((int32_t)(mm), 0, 0)
#define Move_Reverse(mm)   Motion_MoveMM(-(int32_t)(mm), 0, 0)
#define Turn_Left90()      Motion_Turn90(+1)
#define Turn_Right90()     Motion_Turn90(-1)

#endif /* APP_MOTION_H */
