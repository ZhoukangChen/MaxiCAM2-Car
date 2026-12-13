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
    STATE_FINISHED,
    STATE_FAULT_SENSOR,
    STATE_FAULT_LINE,
    STATE_FAULT_VISION,
    STATE_FAULT_ENCODER,
    STATE_TIMEOUT,
    STATE_ABORTED,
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
static uint8_t g_has_valid_pos;
static int16_t g_last_valid_pos;
static uint32_t g_run_started_ms;
static uint32_t g_state_started_ms;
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
    case STATE_FINISHED: return "FINISHED";
    case STATE_FAULT_SENSOR: return "FAULT_SENSOR";
    case STATE_FAULT_LINE: return "FAULT_LINE";
    case STATE_FAULT_VISION: return "FAULT_VISION";
    case STATE_FAULT_ENCODER: return "FAULT_ENCODER";
    case STATE_TIMEOUT: return "TIMEOUT";
    case STATE_ABORTED: return "ABORTED";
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
static Obstacle obs;
static int32_t total_l, total_r;
static uint32_t sample_no;
static uint32_t last_l_ms, last_r_ms;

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
            board_log_text(" 0 0 " LINE_FOLLOW_VERSION " shadow ");
            board_log_u32(sample_no);
            board_log_text(" "); board_log_i32(total_l);
            board_log_text(" "); board_log_i32(total_r);
            board_log_text(" "); board_log_i32(estimate->position);
            board_log_text(" "); board_log_u32(estimate->confidence);
            board_log_text(" "); board_log_i32(v->curve_hint);
            board_log_text(" "); board_log_u32(v->confidence);
            board_log_text(" "); board_log_u32(v->rx_ok_count);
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
        board_log_text(" fw=" LINE_FOLLOW_VERSION " decision=");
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
        board_log_text(" mode=shadow sample="); board_log_u32(sample_no);
        board_log_text(" totalL="); board_log_i32(total_l);
        board_log_text(" totalR="); board_log_i32(total_r);
        board_log_text(" arc=0 away=0");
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

/* 采集版只有下视模块能决定方向。obs 留在记录路径，不参与电机命令。 */
static void drive_line(RunState *state, const LineEstimate *e, uint32_t now,
                       int16_t *left, int16_t *right)
{
    uint32_t elapsed = now - g_run_started_ms;
    uint32_t base = *state == STATE_FOLLOW ? CAPTURE_CRUISE_PWM : CAPTURE_START_PWM;
    if (elapsed >= FINISH_APPROACH_AFTER_MS) base = FINISH_APPROACH_BASE_DUTY_PERMILLE;
    if (elapsed < MOTOR_START_RAMP_DURATION_MS) {
        uint32_t ramp = elapsed * CAPTURE_CRUISE_PWM / MOTOR_START_RAMP_DURATION_MS;
        if (base > ramp) base = ramp;
    }
    int16_t pos = e->position;
    if (!e->valid || (*state == STATE_FOLLOW && e->confidence < LINE_CONFIDENCE_MID_MIN)) {
        if (++g_line_lost_samples >= CAPTURE_LOST_LIMIT) {
            enter_fault(state, STATE_FAULT_LINE);
            return;
        }
        /* 仅短暂保持方向，禁止长时间盲走或倒车找线。 */
        if (!g_has_valid_pos) {
            motor_brake_hold();
            return;
        }
        pos = g_last_valid_pos;
        if (base > CAPTURE_START_PWM) base = CAPTURE_START_PWM;
    } else {
        g_line_lost_samples = 0U;
    }
    if (*state != STATE_FOLLOW && line_is_start_t_marker(e)) pos = 0;
    if (*state == STATE_FOLLOW && g_t_samples) {
        base = MOTOR_T_APPROACH_DUTY_PERMILLE;
        pos = 0;
    }
    g_vision_base_duty = (uint16_t)base;
    int16_t prev = (g_has_valid_pos && e->confidence >= LINE_CONFIDENCE_HIGH_MIN)
                   ? g_last_valid_pos : pos;
    g_last_valid_pos = pos;
    g_has_valid_pos = 1U;
    if (!base) { motor_coast(); return; }
    if (base <= MOTOR_T_APPROACH_DUTY_PERMILLE && pos == 0) {
        *left = *right = (int16_t)base;
    } else {
        line_control_duty(pos, prev, (uint16_t)base, left, right);
    }
    if (*left < 0) *left = 0;
    if (*right < 0) *right = 0;
    int32_t peak = *left > *right ? *left : *right;
    if (peak > CAPTURE_PEAK_PWM) {
        *left = (int16_t)(*left * CAPTURE_PEAK_PWM / peak);
        *right = (int16_t)(*right * CAPTURE_PEAK_PWM / peak);
    }
    motor_drive_signed(left, right);
}

static uint8_t moving(RunState state)
{
    return state == STATE_START_SEEK_T || state == STATE_START_CLEAR_T || state == STATE_FOLLOW;
}

static void capture_cycle(RunState *state, uint8_t raw, LineSensorResult result,
                          LineSensorStage stage, uint32_t now)
{
    uint8_t fresh;
    const VisionTelemetry *camera = vision_uart_get_state(now, &fresh);
    obstacle_update(&obs, camera, fresh, now);
    const uint8_t valid = result == LINE_SENSOR_OK;
    LineEstimate e = line_estimate_from_raw_tracked(valid ? raw : 0xFFU,
                              g_last_valid_pos, *state == STATE_FOLLOW && g_has_valid_pos);
    int16_t left = 0, right = 0;
    g_vision_base_duty = 0U;
    if (moving(*state)) {
        sample_no++;
        total_l += obs.dl;
        total_r += obs.dr;
        if (obs.dl > 1 || obs.dl < -1) last_l_ms = now;
        if (obs.dr > 1 || obs.dr < -1) last_r_ms = now;
    }
    if (!valid) {
        if (moving(*state)) enter_fault(state, STATE_FAULT_SENSOR);
        log_sensor_error(result, stage);
        g_sensor_good_samples = 0U;
    } else if (g_sensor_good_samples < LINE_SENSOR_SUCCESS_SAMPLES_TO_READY) {
        g_sensor_good_samples++;
    }
    if (*state <= STATE_READY) {
        if (!LINE_SENSOR_CONFIGURATION_CONFIRMED) *state = STATE_CONFIG_LOCKED;
        else if (g_sensor_good_samples < LINE_SENSOR_SUCCESS_SAMPLES_TO_READY) *state = STATE_WAIT_SENSOR;
        else *state = fresh ? STATE_READY : STATE_WAIT_VISION;
    }
    if (*state < STATE_READY) {
        g_button_armed = g_button_released_samples = g_button_pressed_samples = 0U;
        g_button_latched = 0U;
    }
    uint8_t pressed = *state >= STATE_READY && button_press_event();
    if (*state == STATE_READY && pressed) {
        if (!e.valid) {
            board_log_text("START_BLOCKED no line\r\n");
        } else {
            *state = STATE_START_SEEK_T;
            g_state_started_ms = g_run_started_ms = last_l_ms = last_r_ms = now;
            sample_no = 1U;
            total_l = total_r = 0;
            board_log_text("START EMPTY_TRACK_ONLY shadow\r\n");
        }
    } else if (moving(*state) && pressed) {
        enter_fault(state, STATE_ABORTED);
    }
    if (moving(*state)) {
        if (!fresh) enter_fault(state, STATE_FAULT_VISION);
        else if (now - g_run_started_ms >= CAPTURE_RUN_LIMIT_MS) enter_fault(state, STATE_TIMEOUT);
        else if (now - g_run_started_ms >= MOTOR_START_RAMP_DURATION_MS &&
                 (now - last_l_ms >= CAPTURE_ENCODER_TIMEOUT_MS ||
                  now - last_r_ms >= CAPTURE_ENCODER_TIMEOUT_MS)) enter_fault(state, STATE_FAULT_ENCODER);
    }
    if (*state == STATE_START_SEEK_T) {
        if (now - g_state_started_ms >= CAPTURE_START_LIMIT_MS) enter_fault(state, STATE_FAULT_START);
        else if (update_counter(line_is_start_t_marker(&e), &g_t_samples, LINE_T_CONFIRM_SAMPLES)) {
            *state = STATE_START_CLEAR_T;
            g_state_started_ms = now;
            g_t_samples = 0U;
        }
    } else if (*state == STATE_START_CLEAR_T) {
        if (now - g_state_started_ms >= LINE_START_CLEAR_TIMEOUT_MS) enter_fault(state, STATE_FAULT_START);
        else if (update_counter(e.valid && !line_is_start_t_marker(&e) &&
                                e.confidence >= LINE_CONFIDENCE_MID_MIN,
                                &g_normal_line_samples, LINE_NORMAL_LINE_CONFIRM_SAMPLES)) {
            *state = STATE_FOLLOW;
            g_has_valid_pos = 0U;
        }
    } else if (*state == STATE_FOLLOW) {
        const uint8_t hit = line_is_finish_t_marker(&e) ||
            (now - g_run_started_ms >= FINISH_APPROACH_AFTER_MS &&
             e.raw_black_count >= FINISH_APPROACH_MIN_RAW_BLACK);
        if (update_counter(hit, &g_t_samples, LINE_FINISH_T_CONFIRM_SAMPLES)) {
            *state = STATE_FINISHED;
            board_log_text("FINISH_T sensor only\r\n");
        }
    }
    if (moving(*state)) drive_line(state, &e, now, &left, &right);
    else if (*state >= STATE_FINISHED) motor_brake_latched();
    else motor_coast();
    log_sensor_sample(*state, valid ? raw : 0xFFU, &e, left, right, now);
    update_led(*state, now);
}

int main(void)
{
    RunState state = STATE_WAIT_SENSOR;
    motor_driver_init_safe();
    board_init();
    encoder_init();
    line_sensor_init();
    vision_uart_init();
    board_log_text("LINE_FOLLOW_VERSION=" LINE_FOLLOW_VERSION "; EMPTY_TRACK_ONLY; NO AVOIDANCE\r\n");
    for (;;) {
        uint32_t start = board_millis();
        uint8_t raw = 0xFFU;
        LineSensorStage stage = LINE_SENSOR_STAGE_IDLE;
        LineSensorResult result = line_sensor_read(&raw, &stage);
        encoder_poll();
        vision_uart_poll(board_millis());
        capture_cycle(&state, raw, result, stage, board_millis());
        while (board_millis() - start < LINE_SENSOR_SAMPLE_PERIOD_MS)
            vision_uart_poll(board_millis());
    }
}
