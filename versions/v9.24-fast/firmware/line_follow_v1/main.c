#include "board.h"
#include "config.h"
#include "encoder.h"
#include "line_control.h"
#include "line_sensor.h"
#include "motor_driver.h"
#include "vision_uart.h"

#include <stdint.h>

typedef enum {
    STATE_WAIT_SENSOR = 0,
    STATE_CONFIG_LOCKED,
    STATE_READY,
    STATE_START_SEEK_T,
    STATE_START_CLEAR_T,
    STATE_FOLLOW,
    STATE_AVOID_TURN_OUT,
    STATE_AVOID_PASS,
    STATE_AVOID_ALIGN,
    STATE_AVOID_REJOIN,
    STATE_RECOVER_REVERSE,
    STATE_FINISHED,
    STATE_FAULT_SENSOR,
    STATE_FAULT_LINE,
    STATE_FAULT_START
} RunState;

static uint8_t g_sensor_good_samples;
static uint8_t g_line_lost_samples;
static uint8_t g_t_samples;
static uint8_t g_normal_line_samples;
static uint8_t g_button_pressed_samples;
static uint8_t g_button_released_samples;
static uint8_t g_button_latched;
static uint8_t g_button_armed;
static uint8_t g_previous_error_valid;
static uint8_t g_start_ramp_active;
static uint8_t g_has_valid_pos;
static int16_t g_previous_error;
static int16_t g_last_valid_pos;
static uint32_t g_start_ramp_started_ms;
static uint32_t g_run_started_ms;
static uint32_t g_state_started_ms;
static uint32_t g_last_avoid_done_ms;
static uint8_t g_rejoin_centered_samples;
static uint32_t g_last_log_ms;
static uint32_t g_last_led_ms;
static uint8_t g_led_state;

static const char *state_name(RunState state)
{
    switch (state) {
    case STATE_WAIT_SENSOR: return "WAIT_SENSOR";
    case STATE_CONFIG_LOCKED: return "CONFIG_LOCKED";
    case STATE_READY: return "READY";
    case STATE_START_SEEK_T: return "START_SEEK_T";
    case STATE_START_CLEAR_T: return "START_CLEAR_T";
    case STATE_FOLLOW: return "FOLLOW";
    case STATE_AVOID_TURN_OUT: return "AVOID_OUT";
    case STATE_AVOID_PASS: return "AVOID_PASS";
    case STATE_AVOID_ALIGN: return "AVOID_ALIGN";
    case STATE_AVOID_REJOIN: return "AVOID_REJOIN";
    case STATE_RECOVER_REVERSE: return "RECOVER_REV";
    case STATE_FINISHED: return "FINISHED";
    case STATE_FAULT_SENSOR: return "FAULT_SENSOR";
    case STATE_FAULT_LINE: return "FAULT_LINE";
    case STATE_FAULT_START: return "FAULT_START";
    default: return "UNKNOWN";
    }
}

static uint8_t button_press_event(void)
{
    if (board_start_button_pressed() == 0U) {
        g_button_pressed_samples = 0U;
        g_button_latched = 0U;
        if (g_button_released_samples < 3U) {
            g_button_released_samples++;
        }
        if (g_button_released_samples >= 3U) {
            g_button_armed = 1U;
        }
        return 0U;
    }

    g_button_released_samples = 0U;
    if (g_button_armed != 0U) {
        if (g_button_pressed_samples < 3U) {
            g_button_pressed_samples++;
        }
        if (g_button_pressed_samples >= 3U && g_button_latched == 0U) {
            g_button_latched = 1U;
            return 1U;
        }
    } else {
        /* 中文注释：上电时若按钮本来就被按住，不把它误当成新的启动动作。 */
        g_button_pressed_samples = 0U;
    }
    return 0U;
}

static void update_led(RunState state, uint32_t now)
{
    uint32_t interval_ms = 0U;
    uint8_t fixed_on = 0U;

    switch (state) {
    case STATE_WAIT_SENSOR:
        interval_ms = 500U;
        break;
    case STATE_CONFIG_LOCKED:
        interval_ms = 250U;
        break;
    case STATE_READY:
    case STATE_FOLLOW:
    case STATE_FINISHED:
        fixed_on = 1U;
        break;
    case STATE_START_SEEK_T:
        interval_ms = 300U;
        break;
    case STATE_START_CLEAR_T:
        interval_ms = 100U;
        break;
    case STATE_FAULT_SENSOR:
    case STATE_FAULT_LINE:
    case STATE_FAULT_START:
    default:
        interval_ms = 100U;
        break;
    }

    if (interval_ms == 0U) {
        g_led_state = fixed_on;
        board_led_set(g_led_state);
    } else if ((uint32_t)(now - g_last_led_ms) >= interval_ms) {
        g_last_led_ms = now;
        g_led_state ^= 1U;
        board_led_set(g_led_state);
    }
}

static uint16_t g_vision_base_duty = MOTOR_BASE_DUTY_PERMILLE;
static uint8_t g_vis_finish_t_armed;
static uint32_t g_vis_finish_t_seen_ms;
static uint8_t g_vis_obs_samples;
static int8_t g_avoid_dir; /* 中文注释：-1=向左绕障，+1=向右绕障。 */
static int16_t g_arc_last_l;
static int16_t g_arc_last_r;
static uint8_t g_arc_slew_init;

static void arc_slew_reset(void)
{
    g_arc_last_l = 0;
    g_arc_last_r = 0;
    g_arc_slew_init = 0U;
}

static int16_t slew_toward(int16_t cur, int16_t target, int16_t step)
{
    if (target > cur + step) return (int16_t)(cur + step);
    if (target < cur - step) return (int16_t)(cur - step);
    return target;
}

/* 检查八路掩码中是否存在至少 min_run 路连续实心黑，用于区分垂直撞上真黑线与零散地面文字 */
static uint8_t has_contiguous_black(uint8_t mask, uint8_t min_run)
{
    uint8_t run = 0U;
    uint8_t bit = 0U;
    for (bit = 0U; bit < 8U; ++bit) {
        if ((mask & (uint8_t)(1U << bit)) != 0U) {
            run++;
            if (run >= min_run) return 1U;
        } else {
            run = 0U;
        }
    }
    return 0U;
}

/* 绕障专用平滑斜坡输出，消除每帧 PWM 突变导致的“多边形顿挫感”。 */
static void arc_drive_smooth(int16_t *left_duty, int16_t *right_duty)
{
    if (g_arc_slew_init == 0U) {
        g_arc_last_l = *left_duty;
        g_arc_last_r = *right_duty;
        g_arc_slew_init = 1U;
    } else {
        g_arc_last_l = slew_toward(g_arc_last_l, *left_duty, (int16_t)ARC_SLEW_STEP);
        g_arc_last_r = slew_toward(g_arc_last_r, *right_duty, (int16_t)ARC_SLEW_STEP);
    }
    *left_duty = g_arc_last_l;
    *right_duty = g_arc_last_r;
    motor_drive_signed(left_duty, right_duty);
}

/* 33 点 sin(2*pi*i/32) * 1000 查找表，用于连续平滑单侧画弧绕障 */
static const int16_t kSinTab[33] = {
       0,  195,  383,  556,  707,  831,  924,  981,
    1000,  981,  924,  831,  707,  556,  383,  195,
       0, -195, -383, -556, -707, -831, -924, -981,
   -1000, -981, -924, -831, -707, -556, -383, -195,
       0
};

static int32_t sin_2pi_permille(int32_t p_permille)
{
    if (p_permille <= 0 || p_permille >= 1000) return 0;
    const int32_t scaled = p_permille * 32;
    const int32_t idx = scaled / 1000;
    const int32_t rem = scaled % 1000;
    const int32_t y0 = kSinTab[idx];
    const int32_t y1 = kSinTab[idx + 1];
    return y0 + ((y1 - y0) * rem) / 1000;
}

static void log_sensor_sample(RunState state, uint8_t raw, const LineEstimate *estimate,
                              int16_t left_duty, int16_t right_duty, uint32_t now)
{
    if ((uint32_t)(now - g_last_log_ms) < 100U) return;
    g_last_log_ms = now;

    board_log_text("state=");
    board_log_text(state_name(state));
    board_log_text(" raw=0x");
    board_log_hex8(raw);
    board_log_text(" black=0x");
    board_log_hex8(estimate->black_mask);
    board_log_text(" l2fix=");
    board_log_u32(estimate->l2_filled);
    board_log_text(" count=");
    board_log_u32(estimate->black_count);
    board_log_text(" rawCount=");
    board_log_u32(estimate->raw_black_count);
    board_log_text(" b1=");
    board_log_u32(board_start_button_pressed());
    board_log_text(" pos=");
    board_log_i32(estimate->position);
    board_log_text(" conf=");
    board_log_u32(estimate->confidence);
    board_log_text(" pwmL=");
    board_log_i32(left_duty);
    board_log_text(" pwmR=");
    board_log_i32(right_duty);
    {
        uint8_t vis_fresh = 0U;
        const VisionTelemetry *vis = vision_uart_get_state(now, &vis_fresh);
        const int32_t vis_diff_ms = (int32_t)(now - vis->last_rx_ms);
        const uint32_t vis_age_ms =
            (vis->valid != 0U) ? ((vis_diff_ms <= 0) ? 0U : (uint32_t)vis_diff_ms) : 9999U;
        board_log_text(" visOk=");
        board_log_u32(vis->rx_ok_count);
        board_log_text(" visErr=");
        board_log_u32(vis->rx_crc_err_count);
        board_log_text(" visSeq=");
        board_log_u32(vis->seq);
        board_log_text(" visFlags=0x");
        board_log_hex8(vis->flags);
        board_log_text(" visConf=");
        board_log_u32(vis->confidence);
        board_log_text(" visAge=");
        board_log_u32(vis_age_ms);
        board_log_text(" visFresh=");
        board_log_u32(vis_fresh);
        board_log_text(" visCurve=");
        board_log_i32(vis->curve_hint);
        board_log_text(" visBase=");
        board_log_u32(g_vision_base_duty);
    }
    board_log_text("\r\n");
}

static void log_sensor_error(LineSensorResult result, LineSensorStage stage)
{
    board_log_text("I2C_ERR stage=");
    board_log_text(line_sensor_stage_name(stage));
    board_log_text(" code=");
    board_log_text(line_sensor_result_name(result));
    board_log_text("\r\n");
}

static void enter_fault(RunState *state, RunState fault_state)
{
    motor_coast();
    *state = fault_state;
    board_log_text("STOP state=");
    board_log_text(state_name(fault_state));
    board_log_text("\r\n");
}

static uint8_t update_counter(uint8_t condition, uint8_t *counter, uint8_t limit)
{
    if (condition != 0U) {
        if (*counter < limit) (*counter)++;
    } else {
        *counter = 0U;
    }
    return (uint8_t)(*counter >= limit);
}

static uint16_t compute_vision_base_duty(RunState state, uint32_t now)
{
    uint16_t target = MOTOR_BASE_DUTY_PERMILLE;
    if (state == STATE_FOLLOW && g_last_avoid_done_ms != 0U &&
        (uint32_t)(now - g_last_avoid_done_ms) < 450U &&
        g_rejoin_centered_samples < 3U) {
        /* 刚绕障回线自适应保护窗：最长 450ms 稳在 550‰ 咬正车身，连续 3 帧(|pos|<=2)居中即提前解除 */
        target = 550U;
    } else if (state == STATE_FOLLOW && g_run_started_ms != 0U &&
               (uint32_t)(now - g_run_started_ms) >= FINISH_APPROACH_AFTER_MS) {
        /* 起跑 18s 后进入终点慢速进线区，降到 400‰ 拉长终点抓线与刹停窗口 */
        target = FINISH_APPROACH_BASE_DUTY_PERMILLE;
    } else if (state == STATE_FOLLOW && g_start_ramp_active == 0U) {
        uint8_t vis_fresh = 0U;
        const VisionTelemetry *vis = vision_uart_get_state(now, &vis_fresh);
        /* 中文注释：仅在视觉帧新鲜、高置信且识别到有效黑线时介入调速；否则自动回落 500‰。 */
        if (vis_fresh != 0U &&
            (vis->flags & (VISION_FLAG_OBS_VALID | VISION_FLAG_WARN)) != 0U &&
            vis->obs_dist_cm <= VISION_OBS_WARN_DIST_CM) {
            /* 训练版相机预警到前方 42 cm 内障碍物，提前平滑降到 480‰ 稳稳逼近 */
            target = VISION_OBS_WARN_BASE_DUTY_PERMILLE;
        } else if (vis_fresh != 0U &&
            vis->confidence >= VISION_CONF_MIN &&
            (vis->flags & VISION_FLAG_LINE_VALID) != 0U) {
            if ((vis->flags & VISION_FLAG_SHARP_CURVE) != 0U) {
                target = VISION_SHARP_CURVE_BASE_DUTY_PERMILLE;
            } else if ((vis->flags & VISION_FLAG_STRAIGHT_AHEAD) != 0U) {
                target = VISION_STRAIGHT_BASE_DUTY_PERMILLE;
            }
        }
    }

    if (g_vision_base_duty + VISION_SPEED_SLEW_STEP_PERMILLE < target) {
        g_vision_base_duty = (uint16_t)(g_vision_base_duty + VISION_SPEED_SLEW_STEP_PERMILLE);
    } else if (g_vision_base_duty > target + VISION_SPEED_SLEW_STEP_PERMILLE) {
        g_vision_base_duty = (uint16_t)(g_vision_base_duty - VISION_SPEED_SLEW_STEP_PERMILLE);
    } else {
        g_vision_base_duty = target;
    }
    return g_vision_base_duty;
}

static void apply_line_control(RunState state, const LineEstimate *estimate, uint32_t now,
                               int16_t *left_duty, int16_t *right_duty)
{
    if (state == STATE_FOLLOW && g_last_avoid_done_ms != 0U) {
        const uint32_t since_avoid = (uint32_t)(now - g_last_avoid_done_ms);
        if (since_avoid < 50U) {
            g_rejoin_centered_samples = 0U;
        } else if (since_avoid < 450U && g_rejoin_centered_samples < 3U) {
            if (estimate->valid != 0U &&
                estimate->confidence >= LINE_CONFIDENCE_MID_MIN &&
                estimate->position >= -2 && estimate->position <= 2) {
                g_rejoin_centered_samples++;
            } else {
                g_rejoin_centered_samples = 0U;
            }
        }
    }

    uint16_t base_duty = compute_vision_base_duty(state, now);

    if (g_previous_error_valid == 0U) {
        g_previous_error = estimate->position;
        g_previous_error_valid = 1U;
    }

    /* 中文注释：B1 后按经过时间线性爬升基础占空比，并保持方向修正量不变。 */
    if (g_start_ramp_active != 0U) {
        const uint32_t elapsed_ms = now - g_start_ramp_started_ms;
        if (elapsed_ms < MOTOR_START_RAMP_DURATION_MS) {
            base_duty = (uint16_t)(
                ((uint32_t)MOTOR_BASE_DUTY_PERMILLE * elapsed_ms) /
                MOTOR_START_RAMP_DURATION_MS);
        } else {
            g_start_ramp_active = 0U;
        }
    }

    line_control_duty(estimate->position, g_previous_error, base_duty,
                      left_duty, right_duty);
    g_previous_error = estimate->position;

    motor_drive_signed(left_duty, right_duty);
}

int main(void)
{
    RunState state = STATE_WAIT_SENSOR;

    motor_driver_init_safe();
    board_init();
    encoder_init();
    line_sensor_init();
    vision_uart_init();
    board_log_text("LINE_FOLLOW_VERSION=");
    board_log_text(LINE_FOLLOW_VERSION);
    board_log_text("; motors coast; B1 required\r\n");

    for (;;) {
        const uint32_t loop_started_ms = board_millis();
        uint8_t raw = 0U;
        LineSensorStage failed_stage = LINE_SENSOR_STAGE_IDLE;
        const LineSensorResult sensor_result = line_sensor_read(&raw, &failed_stage);
        int16_t left_duty = 0;
        int16_t right_duty = 0;
        uint32_t now = board_millis();
        encoder_poll();
        vision_uart_poll(now);
        const uint8_t use_tracking = (uint8_t)(state == STATE_FOLLOW && g_has_valid_pos != 0U);
        LineEstimate estimate =
            line_estimate_from_raw_tracked(raw, g_last_valid_pos, use_tracking);

        if (sensor_result != LINE_SENSOR_OK) {
            log_sensor_error(sensor_result, failed_stage);
            g_sensor_good_samples = 0U;
            if (state == STATE_START_SEEK_T || state == STATE_START_CLEAR_T ||
                state == STATE_FOLLOW) {
                enter_fault(&state, STATE_FAULT_SENSOR);
            } else if (state != STATE_FINISHED &&
                       state != STATE_FAULT_SENSOR &&
                       state != STATE_FAULT_LINE &&
                       state != STATE_FAULT_START) {
                motor_coast();
                state = STATE_WAIT_SENSOR;
            }
            update_led(state, now);
            board_delay_ms(LINE_SENSOR_SAMPLE_PERIOD_MS);
            continue;
        }

        if (g_sensor_good_samples < LINE_SENSOR_SUCCESS_SAMPLES_TO_READY) {
            g_sensor_good_samples++;
        }

        if (state == STATE_WAIT_SENSOR &&
            g_sensor_good_samples >= LINE_SENSOR_SUCCESS_SAMPLES_TO_READY) {
#if LINE_SENSOR_CONFIGURATION_CONFIRMED
            state = STATE_READY;
            board_log_text("READY; press NUCLEO B1 to start\r\n");
#else
            state = STATE_CONFIG_LOCKED;
            board_log_text("CONFIG_LOCKED; confirm black polarity and X1 side before motion\r\n");
#endif
        }

#if !LINE_SENSOR_CONFIGURATION_CONFIRMED
        /* 中文注释：未核对黑线电平和 X1 左右位置前，只输出传感器日志，永不启动车轮。 */
        if (state == STATE_CONFIG_LOCKED || state == STATE_WAIT_SENSOR) {
            motor_coast();
            log_sensor_sample(state, raw, &estimate, 0U, 0U, now);
            update_led(state, now);
            board_delay_ms(LINE_SENSOR_SAMPLE_PERIOD_MS);
            continue;
        }
#endif

        const uint8_t button_event = button_press_event();
        const uint8_t is_start_t = line_is_start_t_marker(&estimate);
        const uint8_t is_finish_t = line_is_finish_t_marker(&estimate);
        const uint8_t normal_line =
            (uint8_t)(estimate.valid != 0U && is_start_t == 0U);
        uint8_t t_approach_pending = 0U;

        if (state == STATE_READY && button_event != 0U) {
            state = STATE_START_SEEK_T;
            g_state_started_ms = now;
            g_t_samples = 0U;
            g_vis_finish_t_armed = 0U;
            g_vis_obs_samples = 0U;
            g_avoid_dir = -1;
            g_normal_line_samples = 0U;
            g_line_lost_samples = 0U;
            g_previous_error_valid = 0U;
            g_has_valid_pos = 0U;
            g_last_valid_pos = 0;
            g_start_ramp_started_ms = now;
            g_run_started_ms = now;
            g_last_avoid_done_ms = 0U;
            g_start_ramp_active = 1U;
            board_log_text("START; seeking start T; finish detection disabled\r\n");
        }

        if (state == STATE_START_SEEK_T) {
            if ((uint32_t)(now - g_state_started_ms) >= LINE_START_T_TIMEOUT_MS) {
                enter_fault(&state, STATE_FAULT_START);
            } else if (update_counter(is_start_t, &g_t_samples, LINE_T_CONFIRM_SAMPLES) != 0U) {
                state = STATE_START_CLEAR_T;
                g_state_started_ms = now;
                g_t_samples = 0U;
                g_normal_line_samples = 0U;
                board_log_text("START_T_SEEN; clearing start marker\r\n");
            }
        } else if (state == STATE_START_CLEAR_T) {
            if ((uint32_t)(now - g_state_started_ms) >= LINE_START_CLEAR_TIMEOUT_MS) {
                enter_fault(&state, STATE_FAULT_START);
            } else if (update_counter(normal_line, &g_normal_line_samples,
                                      LINE_NORMAL_LINE_CONFIRM_SAMPLES) != 0U) {
                state = STATE_FOLLOW;
                g_t_samples = 0U;
                g_vis_finish_t_armed = 0U;
                g_vis_obs_samples = 0U;
                g_normal_line_samples = 0U;
                g_line_lost_samples = 0U;
                g_previous_error_valid = 0U;
                board_log_text("START_T_CLEARED; finish detection armed\r\n");
            }
        } else if (state == STATE_FOLLOW) {
            uint8_t vis_fresh = 0U;
            const VisionTelemetry *vis = vision_uart_get_state(now, &vis_fresh);
            /* 中文注释：视觉报 FINISH_T 不受 line conf 约束；800ms 内车底压上 >=6 路黑立即锁刹，或全 8 路连续 2 帧（50ms）兜底锁刹。 */
            const uint8_t vis_finish_t = (uint8_t)(
                vis_fresh != 0U &&
                (vis->flags & VISION_FLAG_FINISH_T) != 0U);
            if (vis_finish_t != 0U) {
                g_vis_finish_t_armed = 1U;
                g_vis_finish_t_seen_ms = now;
            } else if (g_vis_finish_t_armed != 0U &&
                       (uint32_t)(now - g_vis_finish_t_seen_ms) > VISION_FINISH_T_ARM_WINDOW_MS) {
                g_vis_finish_t_armed = 0U;
            }

            const uint8_t in_finish_approach = (uint8_t)(
                g_run_started_ms != 0U &&
                (uint32_t)(now - g_run_started_ms) >= FINISH_APPROACH_AFTER_MS);
            const uint8_t finish_sensor_hit = (uint8_t)(
                is_finish_t != 0U ||
                (in_finish_approach != 0U &&
                 estimate.raw_black_count >= FINISH_APPROACH_MIN_RAW_BLACK));
            const uint8_t finish_sensor_cooldown_clear = (uint8_t)(
                g_last_avoid_done_ms == 0U ||
                (uint32_t)(now - g_last_avoid_done_ms) >= 1200U);
            const uint8_t vis_sensor_finish = (uint8_t)(
                in_finish_approach != 0U &&
                g_vis_finish_t_armed != 0U &&
                estimate.raw_black_count >= VISION_FINISH_T_SENSOR_MIN_RAW_BLACK);
            const uint8_t sensor_finish_confirmed = (uint8_t)(
                in_finish_approach != 0U &&
                finish_sensor_cooldown_clear != 0U &&
                update_counter(finish_sensor_hit, &g_t_samples, LINE_FINISH_T_CONFIRM_SAMPLES) != 0U);

            if (vis_sensor_finish != 0U || sensor_finish_confirmed != 0U) {
                /* 中文注释：视觉看到 T + 车底 >=6 路黑，或车底全 8 路连续 2 帧，立即锁刹。 */
                motor_brake_latched();
                state = STATE_FINISHED;
                board_log_text(vis_sensor_finish != 0U
                                   ? "FINISH_T(VISION+SENSOR); brake latched; run locked\r\n"
                                   : "FINISH_T(SENSOR); brake latched; run locked\r\n");
            } else if (VISION_AVOIDANCE_ENABLE != 0U &&
                       g_vis_finish_t_armed == 0U &&
                       g_start_ramp_active == 0U &&
                       (g_last_avoid_done_ms == 0U ||
                        (uint32_t)(now - g_last_avoid_done_ms) >= AVOID_COOLDOWN_MS) &&
                       update_counter(
                           (uint8_t)(((estimate.valid != 0U &&
                                       estimate.position >= -5 &&
                                       estimate.position <= 5) ||
                                      vis->obs_dist_cm <= 22U) &&
                                     vis_fresh != 0U &&
                                     (vis->flags & VISION_FLAG_OBS_VALID) != 0U &&
                                     vis->obs_dist_cm <= VISION_OBS_TRIGGER_DIST_CM &&
                                     vis->obs_width_pct >= VISION_OBS_MIN_WIDTH_PCT),
                           &g_vis_obs_samples,
                           VISION_OBS_CONFIRM_SAMPLES) != 0U) {
                /* 障碍物只在线一侧不压线：obs_offset>=0 表示障碍在右侧 -> 向左绕(-1)；反之向右绕(+1) */
                const uint32_t w_pct = (vis->obs_width_pct > 100U) ? 100U : (uint32_t)vis->obs_width_pct;
                if (AVOID_FORCE_DIR != 0) {
                    g_avoid_dir = (int8_t)AVOID_FORCE_DIR;
                } else {
                    g_avoid_dir = (vis->obs_offset >= 0) ? -1 : 1;
                }
                state = STATE_AVOID_TURN_OUT;
                g_state_started_ms = now;
                g_vis_obs_samples = 0U;
                g_line_lost_samples = 0U;
                arc_slew_reset();
                encoder_reset_segment();
                board_log_text(g_avoid_dir < 0 ? "AVOID_START left w=" : "AVOID_START right w=");
                board_log_u32(w_pct);
                board_log_text("%\r\n");
            } else if (in_finish_approach != 0U && finish_sensor_hit != 0U) {
                /* 18s 后进入终点区，压到 >=5 路黑先降速观察，第 2 帧即锁刹 */
                left_duty = (int16_t)MOTOR_T_APPROACH_DUTY_PERMILLE;
                right_duty = (int16_t)MOTOR_T_APPROACH_DUTY_PERMILLE;
                motor_drive_signed(&left_duty, &right_duty);
                t_approach_pending = 1U;
            }
        } else if (state == STATE_AVOID_TURN_OUT) {
            /* 先硬急刹 180ms 刹停消惯性，再启动编码器闭环连续平滑正弦弧线绕障 */
            const uint32_t elapsed = (uint32_t)(now - g_state_started_ms);
            const uint32_t brake_ms = AVOID_SIN_BRAKE_MS;
            if (brake_ms > 0U && elapsed < brake_ms) {
                left_duty = 0;
                right_duty = 0;
                motor_brake_hold();
                encoder_reset_segment();
            } else {
                int32_t seg_l = 0, seg_r = 0;
                encoder_get_segment(&seg_l, &seg_r);
                const int32_t avg = (seg_l + seg_r) / 2;
                const int32_t p = (avg <= 0) ? 0 : (avg * 1000) / AVOID_SIN_TOTAL_TICKS;

                uint8_t vis_fresh = 0U;
                const VisionTelemetry *vis = vision_uart_get_state(now, &vis_fresh);
                /* 视觉+循迹双重确认已回线：视觉新鲜时要求前方确实看到连续赛道黑线（LINE_VALID 且 conf>=40），过滤地面文字误判；视觉离线时自动降级纯八路 */
                const uint8_t vis_line_ok = (uint8_t)(
                    vis_fresh == 0U ||
                    ((vis->flags & VISION_FLAG_LINE_VALID) != 0U &&
                     vis->confidence >= AVOID_REJOIN_VIS_CONF_MIN));

                const uint8_t perp_solid_line = (uint8_t)(
                    estimate.raw_black_count >= 6U ||
                    has_contiguous_black(estimate.black_mask, 5U) != 0U);

                if (p >= 400 && perp_solid_line != 0U) {
                    /* 垂直撞上真黑线（>=6 路黑或连续 >=5 路实心黑）：不等前视相机，立刻急停 -> 垂直后退 -> 原地同向旋转 */
                    motor_brake_hold();
                    state = STATE_AVOID_PASS;
                    g_state_started_ms = now;
                    board_log_text(g_avoid_dir < 0 ? "AVOID_PERP brake+rev -> spin left\r\n"
                                                   : "AVOID_PERP brake+rev -> spin right\r\n");
                } else if (p >= 400 &&
                    vis_line_ok != 0U &&
                    estimate.raw_black_count >= 1U &&
                    estimate.raw_black_count <= 4U) {
                    state = STATE_FOLLOW;
                    g_last_avoid_done_ms = now;
                    g_vision_base_duty = 450U;
                    g_line_lost_samples = 0U;
                    g_previous_error_valid = 0U;
                    g_last_valid_pos = estimate.position;
                    g_has_valid_pos = 1U;
                    board_log_text("AVOID_DONE(vis+sensor); back to FOLLOW\r\n");
                } else {
                    /* 全程唯一连续平滑画弧：p<=750 走正弦弧，p>750 轮差继续线性递增保持恒定曲率，绝不拉直直到压回黑线 */
                    int32_t target_diff = 0;
                    if (p <= 750) {
                        target_diff = (AVOID_SIN_MAX_DIFF_TICKS * sin_2pi_permille(p)) / 1000;
                    } else {
                        target_diff = -AVOID_SIN_MAX_DIFF_TICKS -
                                      (((p - 750) * AVOID_SIN_MAX_DIFF_TICKS * 3) / 1000);
                    }
                    if (g_avoid_dir > 0) {
                        target_diff = -target_diff;
                    }
                    /* 绕出保持 680‰，过弧顶（p=450..750）线性平滑降至 460‰ 回线，全程跟踪同一 target_diff(p) 轨迹完全不变 */
                    int16_t arc_pwm = AVOID_SIN_BASE_PWM;
                    if (p > 450) {
                        int32_t span = p - 450;
                        if (span > 300) span = 300;
                        arc_pwm = (int16_t)(AVOID_SIN_BASE_PWM -
                                            ((span * (AVOID_SIN_BASE_PWM - AVOID_SIN_REJOIN_END_PWM)) / 300));
                    }
                    encoder_drive_diff(arc_pwm, target_diff, &left_duty, &right_duty);
                    arc_drive_smooth(&left_duty, &right_duty);
                }
            }
        } else if (state == STATE_AVOID_REJOIN) {
            if (estimate.raw_black_count >= 5U) {
                /* 持续回切时垂直撞线（>=5路黑）：急停 -> 垂直后退 -> 压线原地朝绕行方向旋转 */
                motor_brake_hold();
                state = STATE_AVOID_PASS;
                g_state_started_ms = now;
                board_log_text(g_avoid_dir < 0 ? "AVOID_PERP brake+rev -> spin left\r\n"
                                               : "AVOID_PERP brake+rev -> spin right\r\n");
            } else if (estimate.raw_black_count >= 1U &&
                estimate.raw_black_count <= 4U) {
                /* 车底八路 1..4 路压到黑线以绕行同速无缝接管 STATE_FOLLOW，消除回线掉速顿挫 */
                state = STATE_FOLLOW;
                g_last_avoid_done_ms = now;
                g_vision_base_duty = (uint16_t)AVOID_SIN_BASE_PWM;
                g_line_lost_samples = 0U;
                g_previous_error_valid = 0U;
                g_last_valid_pos = estimate.position;
                g_has_valid_pos = 1U;
                board_log_text("AVOID_DONE; back to FOLLOW\r\n");
            } else {
                /* 持续平滑画弧回切，不设超时中断，直到车底八路检测到黑线为止 */
                const int32_t rl = (g_avoid_dir < 0) ? 100 : AVOID_ARC_REJOIN_INNER_RATIO;
                const int32_t rr = (g_avoid_dir < 0) ? AVOID_ARC_REJOIN_INNER_RATIO : 100;
                encoder_drive_ratio(AVOID_ARC_REJOIN_PWM, rl, rr, &left_duty, &right_duty);
                arc_drive_smooth(&left_duty, &right_duty);
            }
        } else if (state == STATE_AVOID_PASS) {
            /* 冲出三步兜底第 1 步：先朝绕行方向向前拐弯 450ms（非原地转），抓到线立刻循线；抓不到再急停后退 */
            const uint32_t elapsed = (uint32_t)(now - g_state_started_ms);
            if (elapsed < AVOID_OVERSHOOT_CURVE_MS) {
                if (elapsed >= 75U &&
                    estimate.raw_black_count >= 1U &&
                    estimate.raw_black_count <= 4U) {
                    state = STATE_FOLLOW;
                    g_last_avoid_done_ms = now;
                    g_vision_base_duty = 450U;
                    g_line_lost_samples = 0U;
                    g_previous_error_valid = 0U;
                    g_last_valid_pos = estimate.position;
                    g_has_valid_pos = 1U;
                    board_log_text("AVOID_CURVE caught line; back to FOLLOW\r\n");
                } else {
                    /* 左绕(g_avoid_dir<0)向前左拐(L=180,R=520)；右绕(g_avoid_dir>0)向前右拐(L=520,R=180) */
                    left_duty = (g_avoid_dir < 0) ? (int16_t)AVOID_OVERSHOOT_CURVE_INNER
                                                  : (int16_t)AVOID_OVERSHOOT_CURVE_OUTER;
                    right_duty = (g_avoid_dir < 0) ? (int16_t)AVOID_OVERSHOOT_CURVE_OUTER
                                                   : (int16_t)AVOID_OVERSHOOT_CURVE_INNER;
                    motor_drive_signed(&left_duty, &right_duty);
                }
            } else if (elapsed < AVOID_OVERSHOOT_CURVE_MS + AVOID_PERP_BRAKE_MS) {
                left_duty = 0;
                right_duty = 0;
                motor_brake_hold();
            } else if ((elapsed >= AVOID_OVERSHOOT_CURVE_MS + AVOID_PERP_BRAKE_MS + 75U &&
                        estimate.raw_black_count >= 1U &&
                        estimate.raw_black_count <= 6U) ||
                       elapsed >= AVOID_OVERSHOOT_CURVE_MS + AVOID_PERP_BRAKE_MS + AVOID_PERP_REV_MAX_MS) {
                motor_brake_hold();
                state = STATE_AVOID_ALIGN;
                g_state_started_ms = now;
                board_log_text(g_avoid_dir < 0 ? "AVOID_PERP line hit -> spin left\r\n"
                                               : "AVOID_PERP line hit -> spin right\r\n");
            } else {
                left_duty = (int16_t)AVOID_PERP_REV_PWM;
                right_duty = (int16_t)AVOID_PERP_REV_PWM;
                motor_drive_signed(&left_duty, &right_duty);
            }
        } else if (state == STATE_AVOID_ALIGN) {
            /* 垂直冲出兜底第 2 步：左绕(g_avoid_dir<0)原地左转(L-,R+)，右绕(g_avoid_dir>0)原地右转(L+,R-) */
            const uint32_t elapsed = (uint32_t)(now - g_state_started_ms);
            if ((elapsed >= 100U &&
                 estimate.raw_black_count >= 1U &&
                 estimate.raw_black_count <= 4U &&
                 estimate.position >= -4 &&
                 estimate.position <= 4) ||
                elapsed >= AVOID_ALIGN_MAX_MS) {
                state = STATE_FOLLOW;
                g_last_avoid_done_ms = now;
                g_vision_base_duty = 300U;
                g_line_lost_samples = 0U;
                g_previous_error_valid = 0U;
                g_last_valid_pos = estimate.position;
                g_has_valid_pos = 1U;
                board_log_text("AVOID_ALIGN done; back to FOLLOW\r\n");
            } else {
                left_duty = (g_avoid_dir < 0) ? (int16_t)(-AVOID_ALIGN_SPIN_PWM)
                                              : (int16_t)AVOID_ALIGN_SPIN_PWM;
                right_duty = (g_avoid_dir < 0) ? (int16_t)AVOID_ALIGN_SPIN_PWM
                                               : (int16_t)(-AVOID_ALIGN_SPIN_PWM);
                motor_drive_signed(&left_duty, &right_duty);
            }
        }

        if (state == STATE_START_SEEK_T || state == STATE_START_CLEAR_T ||
            state == STATE_FOLLOW) {
            /* 中文注释：v0.4 置信度分级：<40 判为噪点/丢线；40–69 中置信抑制微分；>=70 高置信正常控制。 */
            const uint8_t low_confidence = (uint8_t)(
                estimate.valid == 0U ||
                (state == STATE_FOLLOW && estimate.confidence < LINE_CONFIDENCE_MID_MIN));

            if (low_confidence != 0U) {
                uint8_t vis_fresh = 0U;
                const VisionTelemetry *vis = vision_uart_get_state(now, &vis_fresh);
                const uint8_t vis_curve_recovery = (uint8_t)(
                    state == STATE_FOLLOW &&
                    vis_fresh != 0U &&
                    vis->confidence >= VISION_CONF_MIN &&
                    (vis->curve_hint >= VISION_CURVE_ASSIST_MIN_ABS ||
                     vis->curve_hint <= -VISION_CURVE_ASSIST_MIN_ABS));
                const int16_t abs_last =
                    (g_last_valid_pos < 0) ? (int16_t)(-g_last_valid_pos) : g_last_valid_pos;
                const uint8_t edge_recovery =
                    (uint8_t)(state == STATE_FOLLOW &&
                              g_has_valid_pos != 0U &&
                              abs_last >= LINE_EDGE_RECOVERY_MIN_ABS_POS);
                const uint8_t lost_limit = (vis_curve_recovery != 0U || edge_recovery != 0U)
                    ? LINE_EDGE_RECOVERY_MAX_SAMPLES
                    : LINE_SENSOR_LOST_SAMPLES_TO_FAULT;

                if (g_line_lost_samples < lost_limit) {
                    g_line_lost_samples++;
                }
                if (state == STATE_FOLLOW && g_last_avoid_done_ms != 0U &&
                    (uint32_t)(now - g_last_avoid_done_ms) < 250U &&
                    g_line_lost_samples >= 4U) {
                    /* 刚绕回压线 250ms 内立刻全白丢线（100ms），说明垂直冲过黑线：急停->后退->原地同向旋转 */
                    motor_brake_hold();
                    state = STATE_AVOID_PASS;
                    g_state_started_ms = now;
                    g_line_lost_samples = 0U;
                    board_log_text(g_avoid_dir < 0 ? "AVOID_OVERSHOOT rev -> spin left\r\n"
                                                   : "AVOID_OVERSHOOT rev -> spin right\r\n");
                } else if (g_line_lost_samples <= 2U && state == STATE_FOLLOW && g_has_valid_pos != 0U) {
                    /* 中文注释：1-2 帧（25-50ms）短暂闪白防抖，沿用上一帧有效位置平滑前进，绝不立刻反打反转引起抽搐。 */
                    LineEstimate hold_est = estimate;
                    hold_est.position = g_last_valid_pos;
                    apply_line_control(state, &hold_est, now, &left_duty, &right_duty);
                } else if (state == STATE_FOLLOW && vis_fresh != 0U &&
                           vis->confidence >= VISION_CONF_MIN &&
                           (vis->flags & VISION_FLAG_LINE_VALID) != 0U) {
                    /* 中文注释：下视丢线时视觉高置信(>=60)才接管领回赛道，过滤障碍物纹路假折线。 */
                    g_line_lost_samples = 0U;
                    const int16_t steer = (int16_t)((int32_t)vis->curve_hint * 2);
                    int16_t l_cmd = (int16_t)(680 + steer);
                    int16_t r_cmd = (int16_t)(((int32_t)(680 - steer) * 80) / 100);
                    if (l_cmd < 120) l_cmd = 120;
                    if (r_cmd < 100) r_cmd = 100;
                    left_duty = l_cmd;
                    right_duty = r_cmd;
                    motor_drive_signed(&left_duty, &right_duty);
                } else if (g_line_lost_samples >= lost_limit) {
                    if (COMPETITION_REVERSE_RECOVERY_ENABLE != 0U && state == STATE_FOLLOW) {
                        /* 中文注释：下视与视觉同时丢线超时，慢速直退找线，绝不 FAULT_LINE 放弃比赛。 */
                        state = STATE_RECOVER_REVERSE;
                        g_state_started_ms = now;
                        g_line_lost_samples = 0U;
                        board_log_text("RECOVER_REV start\r\n");
                    } else if (state == STATE_START_CLEAR_T) {
                        /* 中文注释：起步离开 T 后若短暂未压到竖线，直接进 FOLLOW 交由视觉/倒退找线，不提前弃权。 */
                        state = STATE_FOLLOW;
                        g_line_lost_samples = 0U;
                        board_log_text("START_CLEAR_T -> FOLLOW(vision rescue)\r\n");
                    } else {
                        enter_fault(&state, STATE_FAULT_LINE);
                    }
                } else if (edge_recovery != 0U) {
                    /* 中文注释：脚下刚从左/右边缘滑出时优先顺着滑出方向找回脚下的线，避免被远方下一弯带偏。 */
                    LineEstimate recovery_est = estimate;
                    recovery_est.position = (g_last_valid_pos > 0) ? 7 : -7;
                    apply_line_control(state, &recovery_est, now, &left_duty, &right_duty);
                } else if (vis_curve_recovery != 0U) {
                    /* 中文注释：车底在中间丢线或跳变无方向时，由高置信视觉急弯方向强转过弯，防止直冲出弯。 */
                    LineEstimate recovery_est = estimate;
                    recovery_est.position = (vis->curve_hint > 0) ? 7 : -7;
                    apply_line_control(state, &recovery_est, now, &left_duty, &right_duty);
                } else if (state == STATE_FOLLOW) {
                    /* 中文注释：直道短暂闪白期间保持稳健直行惯性滑过，超时 300ms 仍无线再停机。 */
                    left_duty = (int16_t)((MOTOR_BASE_DUTY_PERMILLE * 70U) / 100U);
                    right_duty = left_duty;
                    motor_drive_signed(&left_duty, &right_duty);
                } else {
                    motor_coast();
                }
            } else {
                g_line_lost_samples = 0U;
                g_last_valid_pos = estimate.position;
                g_has_valid_pos = 1U;
                if (state == STATE_FOLLOW && estimate.confidence < LINE_CONFIDENCE_HIGH_MIN) {
                    /* 中文注释：中置信度帧（40–69）抑制 D 微分冲击，平滑过渡。 */
                    g_previous_error_valid = 0U;
                }
                if (t_approach_pending == 0U) {
                    apply_line_control(state, &estimate, now, &left_duty, &right_duty);
                }
            }
        } else if (state == STATE_RECOVER_REVERSE) {
            uint8_t vis_fresh = 0U;
            const VisionTelemetry *vis = vision_uart_get_state(now, &vis_fresh);
            const uint32_t elapsed = (uint32_t)(now - g_state_started_ms);
            if (estimate.valid != 0U &&
                estimate.confidence >= LINE_CONFIDENCE_MID_MIN &&
                estimate.raw_black_count >= 1U &&
                estimate.raw_black_count <= 6U) {
                /* 中文注释：慢速直退重新压回黑线，拉低基准速度稳健重入弯，并刷新 1s 冷却防斜压误判终点 T。 */
                state = STATE_FOLLOW;
                g_last_avoid_done_ms = now;
                g_line_lost_samples = 0U;
                g_previous_error_valid = 0U;
                g_last_valid_pos = estimate.position;
                g_has_valid_pos = 1U;
                g_vision_base_duty = 460U;
                board_log_text("RECOVER_REV ok; slow rejoin FOLLOW\r\n");
            } else if (elapsed >= 400U && vis_fresh != 0U &&
                       (vis->flags & VISION_FLAG_LINE_VALID) != 0U) {
                /* 中文注释：倒退中相机重新看到黑线，立刻切回 FOLLOW 由视觉闭环领回赛道。 */
                state = STATE_FOLLOW;
                g_last_avoid_done_ms = now;
                g_line_lost_samples = 0U;
                g_previous_error_valid = 0U;
                g_vision_base_duty = 460U;
                board_log_text("RECOVER_REV vision found line; rejoin FOLLOW\r\n");
            } else if (elapsed >= REVERSE_RECOVERY_MAX_MS) {
                /* 中文注释：比赛永不因丢线主动停机弃权，倒退满时限后切回 FOLLOW 继续等待视觉/下视找线。 */
                state = STATE_FOLLOW;
                g_line_lost_samples = 0U;
                g_vision_base_duty = 460U;
                board_log_text("RECOVER_REV max -> retry FOLLOW\r\n");
            } else {
                left_duty = (int16_t)REVERSE_RECOVERY_DUTY_PERMILLE;
                right_duty = (int16_t)REVERSE_RECOVERY_DUTY_PERMILLE;
                motor_drive_signed(&left_duty, &right_duty);
            }
        } else if (state != STATE_FINISHED &&
                   state != STATE_AVOID_TURN_OUT &&
                   state != STATE_AVOID_ALIGN &&
                   state != STATE_AVOID_PASS &&
                   state != STATE_AVOID_REJOIN) {
            motor_coast();
        }

        log_sensor_sample(state, raw, &estimate, left_duty, right_duty, now);
        update_led(state, now);

        while ((uint32_t)(board_millis() - loop_started_ms) < LINE_SENSOR_SAMPLE_PERIOD_MS) {
            /* 中文注释：等待 25ms 周期期间持续轮询 UART4，避免 115200 baud 接收溢出 ORE。 */
            vision_uart_poll(board_millis());
        }
    }
}
