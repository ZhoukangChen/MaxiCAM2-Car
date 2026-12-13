#include "board.h"
#include "config.h"
#include "encoder.h"
#include "line_control.h"
#include "line_sensor.h"
#include "motor_driver.h"
#include "vision_uart.h"
#include "obstacle.h"

#include <stdint.h>

typedef enum {
    STATE_WAIT_SENSOR = 0,
    STATE_CONFIG_LOCKED,
    STATE_WAIT_VISION,
    STATE_READY,
    STATE_START_SEEK_T,
    STATE_START_CLEAR_T,
    STATE_FOLLOW,
    STATE_OBS_BRAKE,
    STATE_AVOID_TURN_OUT,
    STATE_AVOID_PASS,
    STATE_AVOID_ALIGN,
    STATE_AVOID_REJOIN,
    STATE_RECOVER_REVERSE,
    STATE_FINISHED,
    STATE_FAULT_SENSOR,
    STATE_FAULT_LINE,
    STATE_FAULT_VISION,
    STATE_ABORTED,
    STATE_FAULT_OBS,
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
static uint32_t g_last_log_ms;
static uint32_t g_last_led_ms;
static uint8_t g_led_state;

static const char *state_name(RunState state)
{
    switch (state) {
    case STATE_WAIT_VISION: return "WAIT_VISION";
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
    case STATE_OBS_BRAKE: return "OBS_BRAKE";
    case STATE_FAULT_VISION: return "FAULT_VISION";
    case STATE_ABORTED: return "ABORTED";
    case STATE_FAULT_OBS: return "FAULT_OBS";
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
static Obstacle obs;
static uint8_t left_line, rejoin_votes, cleared_once;
static uint32_t last_clear_ms;
static int32_t progress, brake_l, brake_r;
static uint8_t rejoin_ready(const LineEstimate *e, int32_t p)
{
    if (!e->raw_black_count) left_line = 1U;
    if (left_line && p >= 500 && e->valid &&
        e->confidence >= LINE_CONFIDENCE_MID_MIN &&
        e->raw_black_count >= 1U && e->raw_black_count <= 6U) {
        if (++rejoin_votes >= 2U) return 1U;
    } else rejoin_votes = 0U;
    return 0U;
}
static int8_t g_avoid_dir; /* 中文注释：-1=向左绕障，+1=向右绕障。 */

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
    static RunState last_state;
    if (state == last_state && now - g_last_log_ms < 100U) {
        if (state > STATE_READY && state < STATE_FINISHED) {
            /* 活动时在完整快照间插入紧凑决策行，控制在 115200 的发送预算内。 */
            uint8_t fresh;
            const VisionTelemetry *v = vision_uart_get_state(now, &fresh);
            board_log_text("tick "); board_log_u32(now);
            board_log_text(" "); board_log_text(state_name(state));
            board_log_text(" "); board_log_u32(v->seq);
            board_log_text(" "); board_log_u32(v->flags);
            board_log_text(" "); board_log_u32(v->track_id);
            board_log_text(" "); board_log_u32(v->obs_dist_cm);
            board_log_text(" "); board_log_i32(v->obs_offset);
            board_log_text(" "); board_log_i32((int32_t)(now - v->last_rx_ms));
            board_log_text(" "); board_log_text(obs.reason);
            board_log_text(" "); board_log_u32(obs.limit);
            board_log_text(" "); board_log_u32(obs.speed);
            board_log_text(" "); board_log_i32(obs.dl);
            board_log_text(" "); board_log_i32(obs.dr);
            board_log_text(" "); board_log_i32(left_duty);
            board_log_text(" "); board_log_i32(right_duty);
            board_log_text(" "); board_log_u32(raw);
            board_log_text(" "); board_log_i32(progress);
            board_log_text(" "); board_log_u32(left_line);
            board_log_text("\r\n");
        }
        return;
    }
    last_state = state;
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
        board_log_text(" fw=" LINE_FOLLOW_VERSION " mode=active decision=");
        board_log_text(obs.reason ? obs.reason : "init");
        board_log_text(" ms="); board_log_u32(now);
        board_log_text(" obsId="); board_log_u32(vis->track_id);
        board_log_text(" dist="); board_log_u32(vis->obs_dist_cm);
        board_log_text(" width="); board_log_u32(vis->obs_width_pct);
        board_log_text(" offset="); board_log_i32(vis->obs_offset);
        board_log_text(" votes="); board_log_u32(obs.votes);
        board_log_text(" slow="); board_log_u32(obs.slow);
        board_log_text(" limit="); board_log_u32(obs.limit);
        board_log_text(" speed="); board_log_u32(obs.speed);
        board_log_text(" dl="); board_log_i32(obs.dl);
        board_log_text(" dr="); board_log_i32(obs.dr);
        board_log_text(" quiet="); board_log_u32(obs.quiet);
        board_log_text(" brakeL="); board_log_i32(brake_l);
        board_log_text(" brakeR="); board_log_i32(brake_r);
        board_log_text(" arc="); board_log_i32(progress);
        board_log_text(" away="); board_log_u32(left_line);
        board_log_text(" gap="); board_log_u32(vis->gaps);
        board_log_text(" dup="); board_log_u32(vis->duplicates);
        board_log_text(" ore="); board_log_u32(vis->ore);
        board_log_text(" fe="); board_log_u32(vis->framing);
        board_log_text(" overflow="); board_log_u32(vis->overflow);
        board_log_text(" invalid="); board_log_u32(vis->invalid);
        board_log_text(" maxGap="); board_log_u32(vis->max_gap_ms);
        board_log_text(" rxBytes="); board_log_u32(vis->bytes);
        board_log_text(" pc11="); board_log_u32(vis->pc11_edges);
        board_log_text(" pc10="); board_log_u32(vis->pc10_edges);
        board_log_text(" txDrop="); board_log_u32(board_tx_drops());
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
    motor_brake_latched();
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
        (uint32_t)(now - g_last_avoid_done_ms) < 450U) {
        /* 刚绕障压线前 450ms 稳在 300‰ 慢速咬线，彻底消除斜穿惯性冲过黑线 */
        target = 300U;
    } else if (state == STATE_FOLLOW && g_run_started_ms != 0U &&
               (uint32_t)(now - g_run_started_ms) >= FINISH_APPROACH_AFTER_MS) {
        /* 起跑 18s 后进入终点慢速进线区，降到 400‰ 拉长终点抓线与刹停窗口 */
        target = FINISH_APPROACH_BASE_DUTY_PERMILLE;
    } else if (state == STATE_FOLLOW && g_start_ramp_active == 0U) {
        uint8_t vis_fresh = 0U;
        const VisionTelemetry *vis = vision_uart_get_state(now, &vis_fresh);
        if (vis_fresh != 0U &&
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
    if (obs.slow && g_vision_base_duty > VISION_OBS_SLOW_BASE_DUTY_PERMILLE)
        g_vision_base_duty = VISION_OBS_SLOW_BASE_DUTY_PERMILLE;
    return g_vision_base_duty;
}

/* 统一缩放两轮，保持原有差速比例，覆盖起步和丢线时的直写路径。 */
static void drive_approach(int16_t *l, int16_t *r)
{
    int32_t peak = *l > *r ? *l : *r;
    int32_t cap = VISION_OBS_SLOW_BASE_DUTY_PERMILLE;
    if (obs.slow && peak > cap) {
        *l = (int16_t)(*l * cap / peak);
        *r = (int16_t)(*r * cap / peak);
    }
    motor_drive_signed(l, r);
}

static void apply_line_control(RunState state, const LineEstimate *estimate, uint32_t now,
                               int16_t *left_duty, int16_t *right_duty)
{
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

    drive_approach(left_duty, right_duty);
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
        now = board_millis();
        uint8_t fresh = 0U;
        const VisionTelemetry *camera = vision_uart_get_state(now, &fresh);
        obstacle_update(&obs, camera, fresh, now);
        const uint8_t use_tracking = (uint8_t)(state == STATE_FOLLOW && g_has_valid_pos != 0U);
        LineEstimate estimate =
            line_estimate_from_raw_tracked(raw, g_last_valid_pos, use_tracking);

        if (sensor_result != LINE_SENSOR_OK) {
            log_sensor_error(sensor_result, failed_stage);
            g_sensor_good_samples = 0U;
            if (state >= STATE_START_SEEK_T && state < STATE_FINISHED) {
                enter_fault(&state, STATE_FAULT_SENSOR);
            } else if (state < STATE_START_SEEK_T) {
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

        if (state == STATE_READY && !fresh) state = STATE_WAIT_VISION;
        if ((state == STATE_WAIT_SENSOR || state == STATE_WAIT_VISION) &&
            g_sensor_good_samples >= LINE_SENSOR_SUCCESS_SAMPLES_TO_READY) {
#if LINE_SENSOR_CONFIGURATION_CONFIRMED
            if (fresh) {
                state = STATE_READY;
                board_log_text("READY; press NUCLEO B1 to start\r\n");
            } else state = STATE_WAIT_VISION;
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

        /* 失联期间按住 B1 不会在恢复通信时自动起跑。 */
        if (state == STATE_WAIT_VISION) {
            g_button_armed = g_button_released_samples = g_button_pressed_samples = 0U;
        }
        const uint8_t button_event = button_press_event();
        const uint8_t is_start_t = line_is_start_t_marker(&estimate);
        const uint8_t is_finish_t = line_is_finish_t_marker(&estimate);
        const uint8_t normal_line =
            (uint8_t)(estimate.valid != 0U && is_start_t == 0U);
        uint8_t t_approach_pending = 0U;

        if (state >= STATE_START_SEEK_T && state < STATE_FINISHED && !fresh)
            enter_fault(&state, STATE_FAULT_VISION);
        if (button_event && state >= STATE_START_SEEK_T && state < STATE_FINISHED) enter_fault(&state, STATE_ABORTED);
        if (state == STATE_READY && button_event && (!fresh || obs.stop)) {
            board_log_text("START_BLOCKED vision or near obstacle\r\n");
        } else if (state == STATE_READY && button_event != 0U) {
            state = STATE_START_SEEK_T;
            g_state_started_ms = now;
            g_t_samples = 0U;
            g_vis_finish_t_armed = 0U;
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

        if ((state == STATE_START_SEEK_T || state == STATE_START_CLEAR_T) && obs.stop) {
            enter_fault(&state, STATE_FAULT_OBS);
        } else if (state == STATE_START_SEEK_T) {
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
                g_normal_line_samples = 0U;
                g_line_lost_samples = 0U;
                g_previous_error_valid = 0U;
                board_log_text("START_T_CLEARED; finish detection armed\r\n");
            }
        } else if (state == STATE_FOLLOW) {
            uint8_t vis_fresh = 0U;
            const VisionTelemetry *vis = vision_uart_get_state(now, &vis_fresh);
            /* 视觉 T 只记录时间，必须再有下视横线证据才能锁刹。 */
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
                (uint32_t)(now - g_last_avoid_done_ms) >= 300U);
            const uint8_t vis_sensor_finish = (uint8_t)(
                in_finish_approach != 0U &&
                g_vis_finish_t_armed != 0U &&
                estimate.raw_black_count >= VISION_FINISH_T_SENSOR_MIN_RAW_BLACK);
            /* 完整横线不受时间和回线冷却屏蔽。弱证据仍需进入减速区且冷却结束。 */
            const uint8_t pending_finish = is_finish_t ||
                (in_finish_approach && finish_sensor_cooldown_clear && finish_sensor_hit);
            const uint8_t sensor_finish_confirmed =
                update_counter(pending_finish, &g_t_samples, LINE_FINISH_T_CONFIRM_SAMPLES);

            if (vis_sensor_finish != 0U || sensor_finish_confirmed != 0U) {
                /* 终点确认优先级高于新绕障。 */
                motor_brake_latched();
                state = STATE_FINISHED;
                board_log_text(vis_sensor_finish != 0U
                                   ? "FINISH_T(VISION+SENSOR); brake latched; run locked\r\n"
                                   : "FINISH_T(SENSOR); brake latched; run locked\r\n");
            } else if (obs.stop) {
                motor_brake_hold();
                obstacle_lock(&obs, now);
                encoder_reset_segment();
                brake_l = brake_r = progress = 0;
                left_line = rejoin_votes = 0U;
                state = STATE_OBS_BRAKE;
                g_state_started_ms = now;
                g_line_lost_samples = 0U;
                g_start_ramp_active = 0U;
                g_t_samples = 0U;
            } else if (pending_finish) {
                /* 第一次命中即减速，下一周期继续确认。 */
                left_duty = (int16_t)MOTOR_T_APPROACH_DUTY_PERMILLE;
                right_duty = (int16_t)MOTOR_T_APPROACH_DUTY_PERMILLE;
                motor_drive_signed(&left_duty, &right_duty);
                t_approach_pending = 1U;
            }
        } else if (state == STATE_OBS_BRAKE) {
            motor_brake_hold();
            encoder_get_segment(&brake_l, &brake_r);
            uint8_t ready_to_turn = obstacle_can_turn(&obs, camera, now);
            if (now - g_state_started_ms >= OBS_BRAKE_TIMEOUT_MS) {
                enter_fault(&state, STATE_FAULT_OBS);
            } else if (ready_to_turn == 2U) {
                if (normal_line && estimate.confidence >= LINE_CONFIDENCE_MID_MIN &&
                    (!cleared_once || now - last_clear_ms > 2000U)) {
                    cleared_once = 1U;
                    last_clear_ms = now;
                    state = STATE_FOLLOW;
                    g_previous_error_valid = 0;
                    g_vision_base_duty = 260U;
                    board_log_text("OBS_CLEAR slow resume\r\n");
                }
            } else if (ready_to_turn == 1U) {
                g_avoid_dir = obs.direction;
                state = STATE_AVOID_TURN_OUT;
                g_state_started_ms = now;
                encoder_reset_segment();
                board_log_text(g_avoid_dir < 0 ? "AVOID_START left\r\n" : "AVOID_START right\r\n");
            }
        } else if (state == STATE_AVOID_TURN_OUT) {
            const uint32_t elapsed = now - g_state_started_ms;
            if (elapsed >= AVOID_SIN_TIMEOUT_MS) {
                if (progress >= 500 && left_line) {
                    motor_brake_hold();
                    state = STATE_AVOID_REJOIN;
                    progress = AVOID_SIN_REJOIN_START_PERMILLE;
                    g_state_started_ms = now;
                    encoder_reset_segment();
                } else enter_fault(&state, STATE_FAULT_OBS);
            } else {
                int32_t seg_l = 0, seg_r = 0;
                encoder_get_segment(&seg_l, &seg_r);
                const int32_t avg = (seg_l + seg_r) / 2;
                /* 在轮差目标回到零时维持等程直行，再从同一相位开始回切。 */
                int32_t phase = avg;
                if (avg > AVOID_SIN_TOTAL_TICKS/2) {
                    int32_t extra = avg - AVOID_SIN_TOTAL_TICKS/2;
                    phase -= extra < AVOID_PASS_TICKS ? extra : AVOID_PASS_TICKS;
                }
                const int32_t p = phase <= 0 ? 0 : phase * 1000 / AVOID_SIN_TOTAL_TICKS;

                progress = p;
                if (rejoin_ready(&estimate, p)) {
                    obstacle_passed(now);
                    state = STATE_FOLLOW;
                    g_last_avoid_done_ms = now;
                    g_vision_base_duty = 300U;
                    g_line_lost_samples = 0U;
                    g_previous_error_valid = 0U;
                    g_last_valid_pos = estimate.position;
                    g_has_valid_pos = 1U;
                    board_log_text("AVOID_DONE(smooth arc); back to FOLLOW\r\n");
                } else if (p >= 750) {
                    /* 到达回切角(p=75%)仍未压线时不再拉直，直接持续画弧回切直到检测到黑线 */
                    motor_brake_hold();
                    state = STATE_AVOID_REJOIN;
                    g_state_started_ms = now;
                    encoder_reset_segment();
                    board_log_text("AVOID_REJOIN(arc hold)\r\n");
                } else {
                    /* 过弧顶(p>=50%)后降速拉长下视抓线窗口；若相机已高置信看到黑线则提前视觉对准顺向切回 */
                    uint8_t vis_fresh = 0U;
                    const VisionTelemetry *vis = vision_uart_get_state(now, &vis_fresh);
                    if (left_line && p >= AVOID_SIN_REJOIN_START_PERMILLE &&
                        vis_fresh != 0U &&
                        vis->confidence >= VISION_CONF_MIN &&
                        (vis->flags & VISION_FLAG_LINE_VALID) != 0U) {
                        const int16_t steer = (int16_t)((int32_t)vis->curve_hint * 2);
                        int16_t l_cmd = (int16_t)(450 + steer);
                        int16_t r_cmd = (int16_t)(450 - steer);
                        if (l_cmd < 120) l_cmd = 120;
                        if (r_cmd < 120) r_cmd = 120;
                        left_duty = l_cmd;
                        right_duty = r_cmd;
                        motor_drive_signed(&left_duty, &right_duty);
                    } else {
                        const int16_t arc_pwm = (p >= 500) ? 450 : AVOID_SIN_BASE_PWM;
                        int32_t target_diff = (AVOID_SIN_MAX_DIFF_TICKS * sin_2pi_permille(p)) / 1000;
                        if (g_avoid_dir > 0) {
                            target_diff = -target_diff;
                        }
                        encoder_drive_diff(arc_pwm, target_diff, &left_duty, &right_duty);
                    }
                }
            }
        } else if (state == STATE_AVOID_REJOIN) {
            const uint32_t elapsed = (uint32_t)(now - g_state_started_ms);
            if (rejoin_ready(&estimate, progress)) {
                obstacle_passed(now);
                state = STATE_FOLLOW;
                g_last_avoid_done_ms = now;
                g_vision_base_duty = 300U;
                g_line_lost_samples = 0U;
                g_previous_error_valid = 0U;
                g_last_valid_pos = estimate.position;
                g_has_valid_pos = 1U;
                board_log_text("AVOID_DONE; back to FOLLOW\r\n");
            } else if (elapsed >= AVOID_REJOIN_MAX_MS + AVOID_SWEEP_MS) {
                enter_fault(&state, STATE_FAULT_LINE);
            } else if (elapsed >= AVOID_REJOIN_MAX_MS) {
                /* 回切没找到线，先反扫再扫回，避免一直朝同侧画圈。 */
                const int turn = (elapsed - AVOID_REJOIN_MAX_MS < 650U) ? g_avoid_dir : -g_avoid_dir;
                left_duty = 230 + turn * 190;
                right_duty = 230 - turn * 190;
                motor_drive_signed(&left_duty, &right_duty);
            } else {
                /* 温和闭环画弧切回黑线；若视觉高置信看到黑线则优先视觉对准 */
                uint8_t vis_fresh = 0U;
                const VisionTelemetry *vis = vision_uart_get_state(now, &vis_fresh);
                if (vis_fresh != 0U &&
                    vis->confidence >= VISION_CONF_MIN &&
                    (vis->flags & VISION_FLAG_LINE_VALID) != 0U) {
                    const int16_t steer = (int16_t)((int32_t)vis->curve_hint * 2);
                    int16_t l_cmd = (int16_t)(AVOID_ARC_REJOIN_PWM + steer);
                    int16_t r_cmd = (int16_t)(AVOID_ARC_REJOIN_PWM - steer);
                    if (l_cmd < 120) l_cmd = 120;
                    if (r_cmd < 120) r_cmd = 120;
                    left_duty = l_cmd;
                    right_duty = r_cmd;
                    motor_drive_signed(&left_duty, &right_duty);
                } else {
                    const int32_t rl = (g_avoid_dir < 0) ? 100 : AVOID_ARC_REJOIN_INNER_RATIO;
                    const int32_t rr = (g_avoid_dir < 0) ? AVOID_ARC_REJOIN_INNER_RATIO : 100;
                    encoder_drive_ratio(AVOID_ARC_REJOIN_PWM, rl, rr, &left_duty, &right_duty);
                }
            }
        }

        if (state == STATE_START_SEEK_T || state == STATE_START_CLEAR_T ||
            state == STATE_FOLLOW) {
            /* 中文注释：v0.4 置信度分级：<40 判为噪点/丢线；40–69 中置信抑制微分；>=70 高置信正常控制。 */
            const uint8_t low_confidence = (uint8_t)(
                estimate.valid == 0U ||
                (state == STATE_FOLLOW && estimate.confidence < LINE_CONFIDENCE_MID_MIN));

            if (t_approach_pending) {
                /* 横线确认期间保留低速，禁止视觉接管覆盖。 */
            } else if (low_confidence != 0U) {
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
                const uint8_t lost_limit = (vis_curve_recovery || edge_recovery || (vis_fresh && vis->confidence >= VISION_CONF_MIN && (vis->flags & VISION_FLAG_LINE_VALID)))
                    ? LINE_EDGE_RECOVERY_MAX_SAMPLES
                    : LINE_SENSOR_LOST_SAMPLES_TO_FAULT;

                if (g_line_lost_samples < 255U) {
                    g_line_lost_samples++;
                }
                if (g_line_lost_samples <= 2U && state == STATE_FOLLOW && g_has_valid_pos != 0U) {
                    /* 中文注释：1-2 帧（25-50ms）短暂闪白防抖，沿用上一帧有效位置平滑前进，绝不立刻反打反转引起抽搐。 */
                    LineEstimate hold_est = estimate;
                    hold_est.position = g_last_valid_pos;
                    apply_line_control(state, &hold_est, now, &left_duty, &right_duty);
                } else if (g_line_lost_samples < lost_limit && state == STATE_FOLLOW && vis_fresh != 0U &&
                           vis->confidence >= VISION_CONF_MIN &&
                           (vis->flags & VISION_FLAG_LINE_VALID) != 0U) {
                    /* 中文注释：下视丢线时视觉高置信(>=60)才接管领回赛道，过滤障碍物纹路假折线。 */
                    const int16_t steer = (int16_t)((int32_t)vis->curve_hint * 2);
                    int16_t l_cmd = (int16_t)(460 + steer);
                    int16_t r_cmd = (int16_t)(((int32_t)(460 - steer) * 80) / 100);
                    if (l_cmd < 100) l_cmd = 100;
                    if (r_cmd < 80) r_cmd = 80;
                    left_duty = l_cmd;
                    right_duty = r_cmd;
                    drive_approach(&left_duty, &right_duty);
                } else if (state == STATE_FOLLOW && g_line_lost_samples >= lost_limit &&
                           g_line_lost_samples < lost_limit + LOST_SWEEP_SAMPLES) {
                    /* 常规滑行/视觉领回无效后，向最后可信方向低速扫描，再反向寻找。 */
                    int sign = g_last_valid_pos ? (g_last_valid_pos > 0 ? 1 : -1) :
                               (vis->curve_hint >= 0 ? 1 : -1);
                    if (g_line_lost_samples - lost_limit >= 12) sign = -sign;
                    left_duty = 250 + sign * 155;
                    right_duty = 250 - sign * 155;
                    drive_approach(&left_duty, &right_duty);
                } else if (g_line_lost_samples >= lost_limit) {
                    if (COMPETITION_REVERSE_RECOVERY_ENABLE != 0U && state == STATE_FOLLOW) {
                        /* 中文注释：下视与视觉同时丢线超时，慢速直退找线，绝不 FAULT_LINE 放弃比赛。 */
                        motor_brake_hold();
                        state = STATE_RECOVER_REVERSE;
                        g_state_started_ms = now;
                        g_line_lost_samples = 0U;
                        board_log_text("RECOVER_REV start\r\n");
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
                    drive_approach(&left_duty, &right_duty);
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
            motor_brake_hold();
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
            } else if (elapsed >= 400U && vis_fresh != 0U && vis->confidence >= VISION_CONF_MIN &&
                       (vis->flags & VISION_FLAG_LINE_VALID) != 0U) {
                /* 中文注释：倒退中相机重新看到黑线，立刻切回 FOLLOW 由视觉闭环领回赛道。 */
                state = STATE_FOLLOW;
                g_last_avoid_done_ms = now;
                g_line_lost_samples = 0U;
                g_previous_error_valid = 0U;
                g_vision_base_duty = 460U;
                board_log_text("RECOVER_REV vision found line; rejoin FOLLOW\r\n");
            } else if (elapsed >= REVERSE_RECOVERY_MAX_MS) {
                enter_fault(&state, STATE_FAULT_LINE);
            } else {
                left_duty = (int16_t)REVERSE_RECOVERY_DUTY_PERMILLE;
                right_duty = (int16_t)REVERSE_RECOVERY_DUTY_PERMILLE;
                motor_drive_signed(&left_duty, &right_duty);
            }
        } else if (state >= STATE_FINISHED) {
            motor_brake_latched();
        } else if (state != STATE_OBS_BRAKE &&
                   state != STATE_AVOID_TURN_OUT &&
                   state != STATE_AVOID_ALIGN &&
                   state != STATE_AVOID_PASS &&
                   state != STATE_AVOID_REJOIN) {
            motor_coast();
        }

        if (state >= STATE_FINISHED || state == STATE_OBS_BRAKE) {
            left_duty = right_duty = 0;
        }
        log_sensor_sample(state, raw, &estimate, left_duty, right_duty, now);
        update_led(state, now);

        while ((uint32_t)(board_millis() - loop_started_ms) < LINE_SENSOR_SAMPLE_PERIOD_MS) {
            /* 中文注释：等待 25ms 周期期间持续轮询 UART4，避免 115200 baud 接收溢出 ORE。 */
            vision_uart_poll(board_millis());
        }
    }
}
