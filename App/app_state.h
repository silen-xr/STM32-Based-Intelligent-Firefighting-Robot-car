/**
 * app_state.h - 车辆状态机
 * 模块1 已实现：IDLE（待机等按键）-> RUN（循迹+避障）
 * 模块2 起补充：SEARCH / ALIGN / EXTINGUISH / DONE（找火/对准/灭火）
 */
#ifndef APP_STATE_H
#define APP_STATE_H

typedef enum {
    ST_IDLE = 0,
    ST_RUN,
    ST_SEARCH,
    ST_ALIGN,
    ST_EXTINGUISH,
    ST_DONE,
    ST_FAULT
} CarState_t;

void       State_Init(void);
void       State_AutoStart(void);       /* AUTO_START=1 时：上电自检后直接进入 RUN */
void       State_Update20ms(void);      /* 20ms 调用 */
CarState_t State_Get(void);
const char *State_Name(CarState_t s);   /* ASCII 名称，OLED/串口用 */
void       Fault_Enter(const char *reason);
const char *Fault_GetReason(void);

#endif /* APP_STATE_H */
