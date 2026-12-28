
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* 标定  */
#define ENC_COUNTS_PER_REV    780       /* 实测手转一圈 ±780（左右一致，2026-12-21）；原 1560 假设不成立 */
#define WHEEL_DIAMETER_MM     65.0f
#define WHEEL_PERIM_MM        204.2f
#define COUNTS_PER_MM         3.82f     /* 780 / 204.2（原 7.64 会让车走位加倍） */
#define WHEEL_TRACK_MM        300.0f    /* 轮距（两后轮中心距）30cm，用户实测 2026-12-21 */
#define CAR_LENGTH_MM         280.0f    /* 车身长 28cm（前后方向），净空/避障余量计算用 */

/* 接线 */
#define ENC_L_SIGN            (-1)      /* 左编码器：正转时计数增加填 +1，减少填 -1 */
#define ENC_R_SIGN            (+1)      /* 右编码器同理 */
#define MOTOR_L_INV           0         /* 1 = 左电机方向取反（装反线兜底） */
#define MOTOR_R_INV           0
#define TRACK_BLACK_LEVEL     0         /* 1 = 黑线输出高电平；0 = 黑线输出低电平（实测：未压线 0x1F，压线某路变 0，故用 0） */
#define TRACK_DIR_REVERSE     0         /* 1 = 循迹传感器排线方向与左右相反 */

/* 控制周期*/
#define CTRL_PERIOD_MS        20        /* 50Hz 控制环 */
#define SENSE_PERIOD_MS       100       /* 感知环（含超声波阻塞测量） */
#define SLOW_PERIOD_MS        500       /* 慢速任务（OLED/串口） */

/* 电机  */
#define PWM_MAX               3599      /* TIM3 ARR=3599，20kHz */
#define PI_KP                 16.0f     /* 起手值；计数口径 780/圈 后 ×2 保持环路增益不变，实测再调 */
#define PI_KI                 1.0f      /* 同上 ×2 */
#define PI_I_MAX              3599      /* 积分限幅 */
#define PI_OUT_MAX            PWM_MAX   /* 输出限幅 ±PWM_MAX(3599) */

/* 循迹 */
#define LINE_V_MMPS           350.0f    /* 直道基准速度 mm/s */
#define LINE_KP               300.0f    /* 输出为左右轮速差 mm/s */
#define LINE_KI               0.0f      /* 弯道持续偏差时再加（0.05 起） */
#define LINE_KD               20.0f
#define LINE_I_MAX            300.0f    /* 积分限幅（mm/s） */
#define LINE_TURN_MAX         500.0f    /* 轮速差限幅（mm/s） */
#define LINE_SLOW_RATIO       0.25f     /* 弯道降速：v = V*(1 - ratio*|err|/2) */

/* ============ 超声波 / 测距导航（虚线仅引导，开阔区靠测距避障） ============ */
#define SONAR_TIMEOUT_MS      30        /* ECHO 高电平测量超时(ms)，超时视为超量程 */
#define OBSTACLE_CM           35.0f     /* 前方小于此距离停车转向。车身300x300，
                                           原地转扫掠半径≈212mm，40cm停转时车角
                                           离墙>=338mm，不会碰墙 */
#define OBSTACLE_CONFIRM_CNT  3         /* 连续 N 次(100ms)确认，防误触发 */
#define SLOW_DIST_CM          60.0f     /* 低于此距离减速一半（先减速后停转） */
#define CLEAR_CM              70.0f     /* 旋转中前方大于此距离视为开阔方向 */
#define CLEAR_CONFIRM_CNT     2         /* 连续 N 次(100ms)确认开阔 */
#define LINE_LOST_GRACE_MS    600       /* 虚线空档容忍时长，超过才进开阔模式 */
#define LINE_START_GRACE_MS   1000      /* 启动缓冲：前 1 秒只直行不循迹（防启动区标记误触发） */
#define OPEN_NAV_SPEED        19        /* 开阔区直行轮速 counts/20ms（≈0.25m/s，按 3.82 counts/mm 换算） */
#define NAV_TURN_SPEED        6         /* 原地转找方向轮速 counts/20ms（物理转速与原 12 相同） */
#define NAV_TURN_DIR          (-1)      /* 近墙转向：+1=右转，-1=左转 */
#define NAV_STOP_MS           200       /* 转向前先停车 */
#define NAV_TURN_COUNTS       600       /* 定角转弯90度单轮编码器计数；实测校准值(1800转135度->按比例得1200) */
#define NAV_TURN_GRACE_MS     600       /* 转弯后直行缓冲，期间不再触发近墙转向（防连续转成掉头） */
#define NAV_TURN_TIMEOUT_MS   3500      /* 找开阔方向超时兜底（≈一整圈） */
#define OPEN_RESEEK_MS        6000      /* 开阔区行驶 X ms 仍没见线，转圈找线 */
#define RESEEK_TIMEOUT_MS     4500      /* 转圈找线超时，恢复直行 */

/* ============ 火焰检测 / 报警（三个点位各只报一次） ============ */
#define FLAME_ACTIVE_LOW      1         /* 1 = 检测到火焰输出低（实测后一行改） */
#define FLAME_CONFIRM_CNT     1         /* 连续 N 次(20ms)才算确认有火 */
#define FIRE_CLEAR_MS         2000      /* 火焰消失 X ms 视为熄灭，重新武装 */
#define FIRE_ALARM_MAX        4         /* 总报警次数封顶 = 4（P1~P4 随机点燃 3 个 + P5 固定 1 个） */
#define FIRE_ALARM_ON_MS      150
#define FIRE_ALARM_OFF_MS     100
#define FIRE_ALARM_BEEPS      2         /* 每处火源报警响 2 声（150ms 响、100ms 停、150ms 响），之后锁存不重复 */
#define FIRE_ALARM_IN_IDLE    2         /* 2=待机测试模式：按下启动按钮前也允许火焰报警响（每次新确认响、不占 4 次比赛报警名额）；0=待机只检测不报警；1=待机响且计入上限 */

/* 蜂鸣器 */
#define BUZZER_ACTIVE_HIGH    0         

/* 限功率 */
#define POWER_FAN_MOTOR_MUTEX 1         /* 1=风机开启期间强制电机停转（互锁，建议保持 1） */
#define MOTOR_PWM_LIMIT       3200      /* 单侧 PWM 限幅(<3599)，压堵转/满油门大电流；要满功率改 3599 */
#define MOTOR_SLEW_STEP       400       /* 每 20ms PWM 最大变化量，抑启动/换向浪涌电流；0=不限斜率 */
#define FAN_ENABLE            1         /* 1=启用板载 PA5 风机驱动；0=禁用（PA5 固定低，Fan_On 空操作） */
#define FAN_BOOT_TEST_MS      0         /* 调试用：上电自检结束后风机强制开 X ms（0=关闭；正式比赛保持0） */

/* ============ 状态机 2 火 ============ */
#define RUN_TIMEOUT_MS        20000     /* 循迹 20s 强制进 SEARCH */
#define SEARCH_TIMEOUT_MS     15000     /* 找火 15s 未找到 -> DONE 放弃 */
#define ALIGN_TIMEOUT_MS      5000      /* 对准 5s 超时 -> 直接吹 */
#define EXTINGUISH_BLOW_MS    5000      /* 单点位吹风时长（P1~P5 检测到火/默认点燃后开风机 5s） */
#define EXTINGUISH_RECHECK_MS 500       /* 吹完复检时长 */
#define EXTINGUISH_RETRY_MAX  3         /* 复燃最多重吹次数 */
#define SEARCH_W_DEGPS        60.0f     /* 原地慢转找火角速度 */
#define ALIGN_W_DEGPS         45.0f     /* 对准微调角速度 */
#define ALIGN_V_MMPS          150.0f    /* 对准前进慢速 */
#define ALIGN_STOP_CM         28.0f     /* 灭火停车距离（25~30cm 区间取 28） */

/* ============ 电池 / 颜色 ============ */
#define VBAT_LOW_V            8.0f      /* 低于此电压进 FAULT（锂电池过放保护） */
#define VBAT_DIV_RATIO        4.0303f   /* (10k+3.3k)/3.3k */
#define COLOR_CONFIRM_FIRE    0         /* 1 = 用颜色 R 优势辅助确认火焰（默认关） */

/* ================= 按键 ================= */
#define BTN_DEBOUNCE_MS       20
#define BTN_LONG_MS           500
#define BTN_STOP_IN_RUN       1         /* RUN 中短按 = 回待机（调试安全开关） */
#define AUTO_START            0         /* 1=上电自检结束后自动进入 RUN（免按键）；0=恢复待机等长按启动 */

/* ================= 开机自检 ================= */
#define SELFTEST_MS           3000      /* 自检总时长：OLED 显示"青岛大学"3 秒 */
#define SELFTEST_BEEP_MS      1000      /* 自检蜂鸣器只响 1 秒 */

/* ================= 比赛航线（正交航点 W0~W16，new.md §4，2026-12-21 重建） ================= */
#define SELFTEST_MODE         0         /* 1=现场调试/自检（循迹+避障反应式）；0=正式比赛航线状态机 */
#define WHEEL_COUNTS_PER_MM   COUNTS_PER_MM     /* 文档命名别名 */
#define REV_COUNTS            ENC_COUNTS_PER_REV

/* ---- 转向标定（实测转向常量，左右分开便于补偿电机不对称） ---- */
#define TURN_LEFT_90_COUNTS   800       /* 左转90°单轮计数；按轮距300mm/3.82counts每mm理论值=900（原800≈80°，W4→W5实测不足90°），再实测微调 */
#define TURN_RIGHT_90_COUNTS  800       /* 右转90°单轮计数；同上，现场实测微调 */
#define W4_W5_TURN_LEFT_COUNTS 695      /* W3倒车后(W4->W5)单独左转90°单轮计数；只影响这一段，独立于TURN_LEFT_90_COUNTS，可单独微调 */
#define TURN_SPEED            6         /* 航线原地转向轮速 counts/20ms（原 12，按 780/圈口径减半=同物理转速） */
#define MOVE_SPEED            22        /* 航线直行轮速 counts/20ms（原 38，同上 ≈250mm/s） */
#define MOVE_SLOW_SPEED       8         /* 末端减速轮速（原 15，同上） */
#define MOVE_DECEL_MM         120       /* 距目标此距离开始减速 */
#define MOVE_STRAIGHT_TRIM_COUNTS  0.30f /* 直行防偏补偿(counts/20ms)：正=右轮多/左轮少修右偏；负=修左偏；0=关闭 */
#define MOVE_REVERSE_TRIM_COUNTS 0  /* 倒车专用防偏补偿(counts/20ms)，不影响前进；负数=右轮倒车更快，修倒车向右后方偏；0=关闭 */
#define MOT_SETTLE_MS         150       /* 到位刹停稳定时长 */
#define MOT_TRACK_GAIN        4.0f      /* 直行循迹微纠增益（轮速差/偏差；2.0→4.0 主动拉回虚线） */
#define MOT_TRACK_MAX         12        /* 微纠轮速差限幅（6→12） */
#define TRACK_GAP_HOLD_MS     250       /* 虚线空档脱线后，保持上次偏差继续纠偏的时长(ms) */
#define ROUTE_STEP_TIMEOUT_MS 25000     /* 单步(转/走/动作)超时 -> FAULT */
#define FIRE_SCAN_MS          1000      /* 到点扇区扫描时长，无触发记 0 */

/* ---- 超声波纵向归零停车距离（new.md §5.2） ---- */
#define W3_SONAR_STOP_MM      450       /* W3 距西墙 450mm 停稳取球 */
#define W3_BALL_PAUSE_MS      10000     /* 进入标定区 A(W3) 停车等待放球时长(ms)，预设 10s，可自行修改 */
#define W2_PAUSE_MS           500       /* 到达 W2 处短暂停车时长(ms)，停一下再继续直行去 W3，可自行修改 */
#define W9_SONAR_STOP_MM      400       /* W9 距南墙 300mm */
#define W11_SONAR_STOP_MM     150       /* W11 距 P5 前缘 150mm */
#define WA7_SONAR_STOP_MM     100       /* W16 分支A 入终止框：超声波距前方 10cm 停（与 WA7_DIST_MM 先到先停） */
#define W14_SONAR_STOP_MM     100       /* W14 B区投球位：超声波距前方 10cm 停（与 W14_DIST_MM 先到先停） */
#define WB1_SONAR_STOP_MM     100       /* W16 分支B 直返终止框：超声波距前方 10cm 停（与 WB1_DIST_MM 先到先停） */

/* ---- 主线航点走位距离(mm)（new.md §4.1） ---- */
#define W1_DIST_MM            1500      /* W0->W1 朝西至 X=1900 */
#define W2_DIST_MM            0         /* W1->W2 南下踩 Y=1800 */
#define W3_DIST_MM            1450      /* W2->W3 西进标定区 A */
#define W4_DIST_MM            650       /* 倒车退隔板东侧 */
#define W5_DIST_MM            1370       /* 南下绕 P1 隔板端 */
#define W6_DIST_MM            630       /* 西进 P1 检测位 */
#define W7_ADV_MM             180       /* W7 朝北对 P1 后前探 10cm 检测火源，检测完倒车 10cm 回原位 */
#define W8_DIST_MM            100       /* 西进 X=300 */
#define W9_DIST_MM            205       /* 南下距南墙 300 */
#define W10_DIST_MM           1040      /* 东进沿 Y=300 至 X=1900 */
#define W11_DIST_MM           344       /* 北上灭 P5 */
#define W12_DIST_MM           304       /* 倒车回路口 */
#define W13_DIST_MM           615      /* 东进 P3 检测位 X=2750 */
#define W14_DIST_MM           1100       /* 东进 B 区投球位 X=3400 */
#define W14_THROW_PAUSE_MS    10000     /* 到 W14 投球位(B区)停车暂停时长(ms)，预设 10s，可自行修改；期间不驱动 SERVO2 */

/* ---- 返程分支 A：灭 P4 后回终止框（new.md §4.2） ---- */
#define WA1_DIST_MM           50      /* W15a 北上沿 X=3400 */
#define WA2_DIST_MM           400       /* W15b 西进绕 P4 隔板 */
#define WA3_DIST_MM           100       /* W15c 	北上对 P4 */
#define WA4_DIST_MM           500       /* W15d 西移撤离 */
#define WA5_DIST_MM           800       /* W15e 北上切 Y=1800 */
#define WA6_DIST_MM           1010      /* W15f 东进至 X=3400 */
#define WA7_DIST_MM           50       /* W16 北入终止框 */
/* ---- 返程分支 B：直返终止框（new.md §4.3） ---- */
#define WB1_DIST_MM           1600      /* W16 沿右侧通道直冲终止框 */

/* ================= 舵机（TIM1 50Hz，CCR 单位微秒） ================= */
#define TURRET_ENABLE         1         /* 1=启用 PA8/PA11 舵机；0=禁用 */
#define SERVO_BOOT_TEST       0         /* 临时调试：开机后出球舵机在 THROW_REST_US 与 THROW_STRIKE_US 间来回循环，测完改回 0 */
#define SERVO_CENTER_US       1500      /* 逻辑中位 1.5ms（实际零点由 offset 修正） */
#define SERVO1_OFFSET_US      0         /* SERVO1(PA8) 转盘舵机零点偏移（实测修正） */
#define SERVO2_OFFSET_US      0         /* SERVO2(PA11) 出球舵机零点偏移（实测修正） */
#define SERVO_SLEW_US         25        /* 每 20ms 最大微秒变化（转盘慢转限速；击打走快速直写） */

/* ---- SERVO1 PA8 (TIM1_CH1)：转盘转球舵机 ---- */
#define TURRET_HOME_US          1500    /* 初始中位：孔 0 对准颜色传感器开槽/投球工位 */
#define TURRET_READ0_US         1500    /* 孔 0 对准颜色传感器开槽的脉宽（上电默认位置） */
#define TURRET_READ1_US         2320    /* 孔 1 对准颜色传感器开槽的脉宽（现场实测微调） */
#define TURRET_READ2_US         680     /* 孔 2 对准颜色传感器开槽的脉宽（现场实测微调） */
#define TURRET_THROW_OFFSET_US  0       /* 投球槽相对颜色传感器槽的脉宽偏置：同槽=0，不同槽现场标定（可正可负） */
#define TURRET_SETTLE_MS        500     /* 转盘到位后稳定等待(ms)，含传感器刷新时间 */
#define TURRET_THROW_SETTLE_MS  400     /* 投球工位到位后稳定等待(ms) */
#define TURRET_COLOR_SAMPLES    3       /* 每个孔平均采样次数 */
#define TURRET_COLOR_SAMPLE_MS  170     /* 采样间隔(ms)，应 >= TCS34725 积分时间 154ms */

/* ---- SERVO2 PA11 (TIM1_CH4)：出球击打舵机 ---- */
#define THROW_REST_US           300    /* 出球舵机回收位（避开转盘，现场实测微调） */
#define THROW_STRIKE_US         1800    /* 出球舵机向上击打位（现场实测微调） */
#define THROW_STRIKE_MS         80      /* 击打保持时长(ms) */
#define THROW_RETURN_MS         300     /* 击打后回收到位等待(ms)，未收回前禁止转盘转动/发车 */

#endif /* APP_CONFIG_H */
