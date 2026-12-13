#ifndef LINE_FOLLOW_CONFIG_H
#define LINE_FOLLOW_CONFIG_H

/* 中文注释：此版本号随每个循线固件构建输出到串口启动信息。 */
/* 相对 v3.6.2 的编码器轮差目标百分比，不是角度。 */
#ifndef ARC_PERCENT
#define ARC_PERCENT 100
#endif
#if ARC_PERCENT < 60 || ARC_PERCENT > 100
#error ARC_PERCENT_out_of_range
#endif
#define STR_INNER(x) #x
#define STR_VALUE(x) STR_INNER(x)
#define LINE_FOLLOW_VERSION "3.6.10-a" STR_VALUE(ARC_PERCENT)
/* 20:06 横切回线初值，最多按原绕出方向纠偏 250 ms。 */
#define ALIGN_WINDOW_MS 250U
#define ALIGN_OUTER_PWM 440
#define ALIGN_INNER_PWM 100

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
/* 起点清除后即允许连续两次原始全黑停车。18 秒以后保留原有斜入终点策略。 */
#define LINE_FINISH_T_REQUIRED_RAW_BLACK_CHANNELS 8U
#define LINE_FINISH_T_CONFIRM_SAMPLES 2U
#define VISION_FINISH_T_ARM_WINDOW_MS 800U
#define VISION_FINISH_T_SENSOR_MIN_RAW_BLACK 5U
/* 起跑 18s 后进入终点减速进线区：基准降到 400‰ 拉长下视抓线窗口，同时允许 >=5 路黑连续 2 帧锁刹 */
#define FINISH_APPROACH_AFTER_MS 18000U
#define FINISH_APPROACH_BASE_DUTY_PERMILLE 400U
#define FINISH_APPROACH_MIN_RAW_BLACK 5U
#define LINE_T_CONFIRM_SAMPLES 2U
#define LINE_NORMAL_LINE_CONFIRM_SAMPLES 3U
#define LINE_START_T_TIMEOUT_MS 15000U
#define LINE_START_CLEAR_TIMEOUT_MS 5000U

/* 中文注释：TIM2 10kHz 慢衰减（驱动<->刹车）PWM；v1.1 高速版直线基准 1000‰，仅过弯降速，待地面赛道复测。 */
#define MOTOR_PWM_TIMER_ARR 1599U
#define MOTOR_MAX_DUTY_PERMILLE 1000U
#define MOTOR_BASE_DUTY_PERMILLE 850U
/* 中文注释：循线与原地转向由闭环/对称满扭矩驱动（0%全局打折）；-20%实测右轮补偿仅用于开环避障直行段。 */
#define MOTOR_RIGHT_COMPENSATION_TENTHS_PERCENT 0
/* 中文注释：从 0 线性升到 1000‰，用时 900ms 防止高速起步打滑；待地面起步复测。 */
#define MOTOR_START_RAMP_DURATION_MS 900U
#define MOTOR_T_APPROACH_DUTY_PERMILLE 120U
/* 850‰ 前进测试版，PD 初值待赛道复核，I=0。 */
#define LINE_CONTROL_KP 380
#define LINE_CONTROL_KD 235
/* 每格降速 4%，急弯按视觉限速。 */
#define LINE_CURVE_SLOW_STEP_PERCENT_PER_ERR 4U
#define MOTOR_NORMAL_CURVE_MIN_INNER_PERMILLE 120
#define LINE_SHARP_CURVE_ERR_THRESHOLD 7
#define MOTOR_SHARP_OUTER_PERMILLE 850
#define MOTOR_SHARP_INNER_REVERSE_PERMILLE 60
#define MOTOR_MAX_REVERSE_PERMILLE 0

/* 中文注释：v1.1 高速版视觉弯道前瞻控速参数（直道 1000‰，急弯提前压至 750‰，斜坡 50‰/25ms 快速入弯减速；初值待赛道复测）。 */
#define VISION_CONF_MIN 60U
#define VISION_STRAIGHT_BASE_DUTY_PERMILLE 850U
#define VISION_SHARP_CURVE_BASE_DUTY_PERMILLE 600U
#define VISION_SPEED_SLEW_STEP_PERMILLE 50U
#define VISION_CURVE_ASSIST_MIN_ABS 30

/* v3.2 试验参数。87 tick/cm 按历史轮周估算，制动距离和图像延迟待地面实测。 */
#define VISION_OBS_SLOW_BASE_DUTY_PERMILLE 480U
#define OBS_WARN_HOLD_MS 180U
#define OBS_STOP_CLEARANCE_CM 20U
#define OBS_PIPELINE_MS 65U
#define OBS_DECEL_CM_S2 240U
#define OBS_TICKS_PER_CM 87U
#define OBS_MIN_BRAKE_CM 22U
#define OBS_MAX_BRAKE_CM 37U
#define OBS_MIN_CLEAR_CM 14U
/* 侧障放宽试验值，仅 13 cm 工况有回放依据。偏移是相机归一化值，框宽是画面百分比。 */
#define NEAR_MIN_CM 10U
#define NEAR_OFFSET_MIN 16
#define NEAR_WIDTH_MAX 30U
#define NEAR_FRAMES 2U
#define OBS_MAX_CLEAR_CM 27U
#define OBS_QUIET_TICKS 3
#define OBS_QUIET_SAMPLES 3U
#define OBS_BRAKE_TIMEOUT_MS 1600U
#define OBS_ENCODER_MAX_AGE_MS 250U
#define OBS_SIDE_DEADBAND 4
/* 20:19 弯道回放初值。相机不传候选原因，只对已确认后稳定偏侧的目标恢复。 */
/* 弯道短时失去路径参考时使用同目标近期投票，20:19 日志回放初值。 */
#define PATH_MEMORY_MS 700U
#define PATH_MIN_VOTES 3
#define EDGE_RECHECK_FRAMES 4U
#define EDGE_OFFSET_MIN 85
/* 放宽贴边复核近距下限至 10 cm，避免弯后急刹停在 12–14 cm 时卡死 unconfirmed。 */
#define EDGE_MIN_CM 10U
#define EDGE_WIDTH_MIN 12U
#define EDGE_WIDTH_MAX 40U
#define EDGE_MAX_DROP_CM 8
#define EDGE_JITTER_CM 2
#define EDGE_FRAME_GAP_MS 100U
#define AVOID_COOLDOWN_MS 1000U
#define AVOID_SIN_BRAKE_MS 220U
#define AVOID_SIN_BASE_PWM 580
/* 按 87 ticks/cm 在侧面多走约 17 cm（1479 ticks），保留原来两段转弯形状。以下均为试验初值。 */
#define AVOID_PASS_TICKS 1479
#define AVOID_SWEEP_MS 1600U
#define LOST_SWEEP_SAMPLES 32U
#define CLEAR_AGAIN_FRAMES 6U
#define AVOID_SIN_TOTAL_TICKS 5600
#define AVOID_SIN_MAX_DIFF_TICKS ((775 * ARC_PERCENT + 50) / 100)
#define AVOID_SIN_REJOIN_START_PERMILLE 550
#define AVOID_SIN_TIMEOUT_MS 5200U
#define AVOID_ARC_REJOIN_PWM 540
#define AVOID_ARC_REJOIN_INNER_RATIO 40
#define AVOID_REJOIN_MAX_MS 3000U

/* 25ms 周期试验参数，制动绕过限幅。 */
#define ARC_STEP 100
#define ARC_CORR_MAX 330
#define ARC_KP 3
#define ARC_KI_DIV 24
#define ARC_KD 2
#define ARC_PASS_BLEND 350
#define SEARCH_PWM 420
#define SEARCH_BIAS ((145 * ARC_PERCENT + 50) / 100)
#endif
