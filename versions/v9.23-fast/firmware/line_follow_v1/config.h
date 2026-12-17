#ifndef LINE_FOLLOW_CONFIG_H
#define LINE_FOLLOW_CONFIG_H

/* 中文注释：此版本号随每个循线固件构建输出到串口启动信息。 */
#define LINE_FOLLOW_VERSION "9.23-fast"

/* 中文注释：白底历史读数为 0xFF，因此第一版按黑线位为 0 解码。 */
#define LINE_SENSOR_BLACK_ACTIVE_LOW 1U

/* 中文注释：用户报告 L2 偏弱；L1、L3 同时识别为黑线时，将 L2 补为黑线。 */
#define LINE_L2_NEIGHBOR_FILL_ENABLE 1U

/*
 * 中文注释：当前测试场白底、黑线极性与 X1 车体方向已确认，设为 1 后 B1 可启动循线。
 * 若更换安装方向或新场地复测发现极性/位序不符，先改回 0 并只读复核。
 */
#define LINE_SENSOR_CONFIGURATION_CONFIRMED 1U

/*
 * 中文注释：0 表示 raw bit7/X1 是车体左侧；用户确认车头前进时 L1/X1 在左、L8/X8 在右。
 * 若重新安装后左右相反，改为 1 反转位序。
 */
#define LINE_SENSOR_ORDER_REVERSED 0U

#define LINE_SENSOR_SAMPLE_PERIOD_MS 25U
#define LINE_SENSOR_SUCCESS_SAMPLES_TO_READY 5U
/* 中文注释：重校准后黑线变窄，直道短暂闪白容错放宽至 12 帧（300ms），避免误触发 FAULT_LINE。 */
#define LINE_SENSOR_LOST_SAMPLES_TO_FAULT 12U
/* 中文注释：从急弯边缘（|pos|>=4）或视觉急弯丢线时，允许强转找线的最大帧数（60*25ms=1500ms=1.5s）。 */
#define LINE_EDGE_RECOVERY_MIN_ABS_POS 4
#define LINE_EDGE_RECOVERY_MAX_SAMPLES 60U
/* 中文注释：v0.4 置信度分级阈值（0–100）；<40 判为噪点/丢线，40–69 中置信抑制微分，>=70 高置信正常控制。 */
#define LINE_CONFIDENCE_MID_MIN 40U
#define LINE_CONFIDENCE_HIGH_MIN 70U

/* 中文注释：起点 T 仍用补偿后的黑态数识别；测试场普通线约4路、T约8路。 */
#define LINE_START_T_MIN_BLACK_CHANNELS 6U
/* 终点判定：弯道斜入终点难以全 8 路压黑，视觉报 FINISH_T 后 800ms 内 >=5 路黑即锁刹；纯车底兜底 >=6 路黑连续 2 帧(50ms)锁刹 */
#define LINE_FINISH_T_REQUIRED_RAW_BLACK_CHANNELS 6U
/* 9.17-fast 终点状态 750‰ 进线：>=5 路黑单帧立即锁刹（防 U 形弯 3-4 路误停，且 750‰ 掠过 2cm 线不漏检） */
#define LINE_FINISH_T_CONFIRM_SAMPLES 1U
#define VISION_FINISH_T_ARM_WINDOW_MS 800U
#define VISION_FINISH_T_SENSOR_MIN_RAW_BLACK 5U
/* 15 s 后进入终点区（降速至 600‰ 平顺过末尾 U 形弯并开启终点 T 检测，仍允许避障） */
#define FINISH_APPROACH_AFTER_MS 15000U
#define FINISH_APPROACH_BASE_DUTY_PERMILLE 600U
#define FINISH_APPROACH_MIN_RAW_BLACK 5U
#define LINE_T_CONFIRM_SAMPLES 2U
#define LINE_NORMAL_LINE_CONFIRM_SAMPLES 3U
#define LINE_START_T_TIMEOUT_MS 15000U
#define LINE_START_CLEAR_TIMEOUT_MS 5000U

/* 中文注释：TIM2 10kHz 慢衰减（驱动<->刹车）PWM；v1.1 高速版直线基准 1000‰，仅过弯降速，待地面赛道复测。 */
#define MOTOR_PWM_TIMER_ARR 1599U
#define MOTOR_MAX_DUTY_PERMILLE 1000U
#define MOTOR_BASE_DUTY_PERMILLE 1000U
/* 中文注释：循线与原地转向由闭环/对称满扭矩驱动（0%全局打折）；-20%实测右轮补偿仅用于开环避障直行段。 */
#define MOTOR_RIGHT_COMPENSATION_TENTHS_PERCENT 0
/* 中文注释：从 0 线性升到 1000‰，用时 300ms 极限压缩起步耗时；待地面起步复测。 */
#define MOTOR_START_RAMP_DURATION_MS 300U
#define MOTOR_T_APPROACH_DUTY_PERMILLE 120U
/* 750‰ 抑摆 PD 参数（Kp=340、Kd=280，稳定无摆头） */
/* 1000‰ 强咬线分段非线性 PD：仅 |err|<=1 保持低 Kp=260 抑直道摆头，|err|>=2 立即叠加 260 强咬线增益 */
#define LINE_CONTROL_KP 260
#define LINE_CONTROL_CURVE_EXTRA_KP 260
#define LINE_CONTROL_KD 420
/* 直道 err=0 保持 1000‰；小弯按 |err| 轻量降速（3%/格），兼顾高弯速与差速抓线 */
#define LINE_CURVE_SLOW_STEP_PERCENT_PER_ERR 3U
#define MOTOR_NORMAL_CURVE_MIN_INNER_PERMILLE 120
#define LINE_SHARP_CURVE_ERR_THRESHOLD 7
#define MOTOR_SHARP_OUTER_PERMILLE 750
#define MOTOR_SHARP_INNER_REVERSE_PERMILLE 60
#define MOTOR_MAX_REVERSE_PERMILLE 850

/* 中文注释：v1.1 高速版视觉弯道前瞻控速参数（直道 1000‰，急弯提前压至 750‰，斜坡 50‰/25ms 快速入弯减速；初值待赛道复测）。 */
#define VISION_CONF_MIN 60U
#define VISION_STRAIGHT_BASE_DUTY_PERMILLE 1000U
#define VISION_SHARP_CURVE_BASE_DUTY_PERMILLE 780U
#define VISION_SPEED_SLEW_STEP_PERMILLE 100U
#define VISION_CURVE_ASSIST_MIN_ABS 30

/* 编码器闭环单侧平滑画弧绕障参数（障碍物仅在线一侧、不压线；AVOID_FORCE_DIR=0 按障碍左右自动选反侧） */
#define VISION_AVOIDANCE_ENABLE 1U
#define AVOID_FORCE_DIR 0
/* 高速版预警 36 cm / 600‰、触发 32 cm，绕出 700‰ -> 回线 580‰，幅度 850 */
#define VISION_OBS_TRIGGER_DIST_CM 32U
/* 对接训练版 v3.5 相机：紧致框宽最低 12%，连续 2 帧确认；36 cm 内预警降速到 600‰ */
#define VISION_OBS_MIN_WIDTH_PCT 12U
#define VISION_OBS_CONFIRM_SAMPLES 2U
#define VISION_OBS_WARN_DIST_CM 36U
#define VISION_OBS_WARN_BASE_DUTY_PERMILLE 600U
#define ARC_SLEW_STEP 110
#define AVOID_COOLDOWN_MS 1000U
/* 绕出快（700‰）、回线稳（线性降到 580‰），全程平滑画弧不冲线 */
#define AVOID_SIN_BRAKE_MS 0U
#define AVOID_SIN_BASE_PWM 700
#define AVOID_SIN_REJOIN_END_PWM 580
#define AVOID_SIN_TOTAL_TICKS 7800
#define AVOID_SIN_MAX_DIFF_TICKS 850
/* 垂直冲出三步兜底：① 先同向向前拐弯 450ms（非原地转）-> ② 未找到再急停 80ms + 后退最多 1000ms -> ③ 压线原地慢转（240‰，比 360‰ 慢 1/3） */
#define AVOID_OVERSHOOT_CURVE_MS 450U
#define AVOID_OVERSHOOT_CURVE_OUTER 520
#define AVOID_OVERSHOOT_CURVE_INNER 180
#define AVOID_PERP_BRAKE_MS 80U
#define AVOID_PERP_REV_MAX_MS 1000U
#define AVOID_PERP_REV_PWM (-320)
#define AVOID_ALIGN_SPIN_PWM 240
#define AVOID_ALIGN_MAX_MS 1200U
/* 回线视觉+车底双重确认阈值：降至 15 避免斜角回线误拒真黑线，同时保留 LINE_VALID 过滤地面字 */
#define AVOID_REJOIN_VIS_CONF_MIN 15U
#define AVOID_SIN_REJOIN_START_PERMILLE 550
#define AVOID_SIN_TIMEOUT_MS 4200U
#define AVOID_ARC_REJOIN_PWM 640
#define AVOID_ARC_REJOIN_INNER_RATIO 58
#define AVOID_REJOIN_MAX_MS 3000U

/* 中文注释：v0.7 比赛脱线慢速直退自救参数（原路退回黑线不盲目转向，防止调头跑反；初值待实测）。 */
#define COMPETITION_REVERSE_RECOVERY_ENABLE 1U
#define REVERSE_RECOVERY_DUTY_PERMILLE (-320)
#define REVERSE_RECOVERY_MAX_MS 1500U

#endif
