#include "line_control.h"

#include "config.h"

#include <stdint.h>

#if LINE_SENSOR_ORDER_REVERSED
static uint8_t reverse_bits(uint8_t value)
{
    uint8_t reversed = 0U;
    for (uint32_t i = 0U; i < 8U; i++) {
        reversed = (uint8_t)((reversed << 1) | (value & 1U));
        value >>= 1;
    }
    return reversed;
}
#endif

static uint8_t score_run_confidence(uint32_t run_len, int16_t center,
                                    int16_t reference_pos, uint8_t has_reference)
{
    uint32_t width_score = 0U;
    uint32_t continuity_score = 50U;

    /* 中文注释：空间宽度分：2–5 路最符合 20mm 黑线，单点基础分低，须靠时间连续性加分。 */
    if (run_len >= 2U && run_len <= 5U) {
        width_score = 50U;
    } else if (run_len == 6U) {
        width_score = 40U;
    } else if (run_len >= 7U) {
        width_score = 35U;
    } else {
        width_score = 20U;
    }

    if (has_reference != 0U) {
        int32_t diff = (int32_t)center - (int32_t)reference_pos;
        if (diff < 0) diff = -diff;

        if (diff <= 2) {
            continuity_score = 50U;
        } else if (diff <= 4) {
            continuity_score = 35U;
        } else if (diff <= 6) {
            continuity_score = 10U;
        } else {
            continuity_score = 0U;
        }
    }

    return (uint8_t)(width_score + continuity_score);
}

LineEstimate line_estimate_from_raw_tracked(uint8_t raw,
                                            int16_t reference_pos,
                                            uint8_t has_reference)
{
    LineEstimate estimate;
    int32_t weighted_sum = 0;

#if LINE_SENSOR_BLACK_ACTIVE_LOW
    estimate.black_mask = (uint8_t)~raw;
#else
    estimate.black_mask = raw;
#endif

    /* 中文注释：保存补位/位序修正前的原始黑探头数，终点判定必须用这项。 */
    estimate.raw_black_count = 0U;
    for (uint32_t sensor = 0U; sensor < 8U; sensor++) {
        if (((estimate.black_mask >> (7U - sensor)) & 1U) != 0U) {
            estimate.raw_black_count++;
        }
    }

    estimate.l2_filled = 0U;
#if LINE_L2_NEIGHBOR_FILL_ENABLE
    /* 中文注释：先按模块物理顺序 X1–X8 补 L2，再按车头方向选择是否反转位序。 */
    {
        const uint8_t l1_mask = (uint8_t)(1U << 7U);
        const uint8_t l2_mask = (uint8_t)(1U << 6U);
        const uint8_t l3_mask = (uint8_t)(1U << 5U);
        const uint8_t neighbour_mask = (uint8_t)(l1_mask | l3_mask);

        if ((estimate.black_mask & neighbour_mask) == neighbour_mask &&
            (estimate.black_mask & l2_mask) == 0U) {
            estimate.black_mask |= l2_mask;
            estimate.l2_filled = 1U;
        }
    }
#endif

#if LINE_SENSOR_ORDER_REVERSED
    estimate.black_mask = reverse_bits(estimate.black_mask);
#endif

    estimate.black_count = 0U;
    for (uint32_t sensor = 0U; sensor < 8U; sensor++) {
        const uint32_t bit_position = 7U - sensor;
        if (((estimate.black_mask >> bit_position) & 1U) != 0U) {
            estimate.black_count++;
        }
    }

    /*
     * 中文注释：v0.4 连通域 + 置信度打分：拆分所有连续黑块，按空间宽度与时间连续性打分（0–100），
     * 选出置信度最高的黑块作为本帧候选，过滤孤立 X1 误触发及跨车头瞬移噪点。
     */
    {
        uint32_t best_start = 0U;
        uint32_t best_len = 0U;
        uint8_t best_conf = 0U;
        int32_t best_abs_jump = 100;
        uint32_t sensor = 0U;

        while (sensor < 8U) {
            if (((estimate.black_mask >> (7U - sensor)) & 1U) == 0U) {
                sensor++;
                continue;
            }
            const uint32_t run_start = sensor;
            while (sensor < 8U &&
                   ((estimate.black_mask >> (7U - sensor)) & 1U) != 0U) {
                sensor++;
            }
            const uint32_t run_len = sensor - run_start;
            int32_t run_sum = 0;
            for (uint32_t i = run_start; i < run_start + run_len; i++) {
                run_sum += ((int32_t)i * 2) - 7;
            }
            const int16_t run_center = (int16_t)(run_sum / (int32_t)run_len);
            const uint8_t run_conf =
                score_run_confidence(run_len, run_center, reference_pos, has_reference);
            int32_t run_jump = has_reference != 0U
                ? ((int32_t)run_center - (int32_t)reference_pos)
                : (int32_t)run_center;
            if (run_jump < 0) run_jump = -run_jump;

            if (best_len == 0U ||
                run_conf > best_conf ||
                (run_conf == best_conf && run_len > best_len) ||
                (run_conf == best_conf && run_len == best_len && run_jump < best_abs_jump)) {
                best_start = run_start;
                best_len = run_len;
                best_conf = run_conf;
                best_abs_jump = run_jump;
            }
        }

        if (best_len > 0U) {
            for (uint32_t i = best_start; i < best_start + best_len; i++) {
                weighted_sum += ((int32_t)i * 2) - 7;
            }
            estimate.valid = 1U;
            estimate.confidence = best_conf;
            estimate.position = (int16_t)(weighted_sum / (int32_t)best_len);
        } else {
            estimate.valid = 0U;
            estimate.confidence = 0U;
            estimate.position = 0;
        }
    }
    return estimate;
}

LineEstimate line_estimate_from_raw(uint8_t raw)
{
    return line_estimate_from_raw_tracked(raw, 0, 0U);
}

uint8_t line_is_start_t_marker(const LineEstimate *estimate)
{
    return (uint8_t)(estimate->black_count >= LINE_START_T_MIN_BLACK_CHANNELS);
}

uint8_t line_is_finish_t_marker(const LineEstimate *estimate)
{
    /* 中文注释：终点只认原始黑探头数达到阈值，不让 L2 补位触发停车。 */
    return (uint8_t)(estimate->raw_black_count >=
                     LINE_FINISH_T_REQUIRED_RAW_BLACK_CHANNELS);
}

static int16_t clamp_signed_duty(int32_t value)
{
    if (value < -(int32_t)MOTOR_MAX_REVERSE_PERMILLE) {
        return (int16_t)(-(int32_t)MOTOR_MAX_REVERSE_PERMILLE);
    }
    if (value > (int32_t)MOTOR_MAX_DUTY_PERMILLE) {
        return (int16_t)MOTOR_MAX_DUTY_PERMILLE;
    }
    return (int16_t)value;
}

void line_control_duty(int16_t error, int16_t previous_error,
                       uint16_t base_permille,
                       int16_t *left_permille, int16_t *right_permille)
{
    /* 中文注释：偏差正值表示黑线在车体右侧，因此左轮加速、右轮减速/反转向右转。 */
    const int16_t abs_error = (error < 0) ? (int16_t)(-error) : error;

    if (abs_error >= LINE_SHARP_CURVE_ERR_THRESHOLD && base_permille > 0U) {
        /* 中文注释：极限边缘（|pos|=7）或边缘找线时启用外轮正转 + 内轮慢衰减反转；分母必须有符号，避免负数被提升为无符号。 */
        const int32_t base_scale = (int32_t)MOTOR_BASE_DUTY_PERMILLE;
        const int16_t outer = (int16_t)(((int32_t)MOTOR_SHARP_OUTER_PERMILLE *
                                         (int32_t)base_permille) / base_scale);
        const int16_t inner = (int16_t)(((int32_t)MOTOR_SHARP_INNER_REVERSE_PERMILLE *
                                         (int32_t)base_permille) / base_scale);
        if (error > 0) {
            *left_permille = clamp_signed_duty(outer);
            *right_permille = clamp_signed_duty(inner);
        } else {
            *left_permille = clamp_signed_duty(inner);
            *right_permille = clamp_signed_duty(outer);
        }
        return;
    }

    /* 中文注释：按 |err| 平滑线性微降基础速度，避免高速过小弯时外轮饱和导致差速不足脱线。 */
    const uint32_t scale_pct = 100U - ((uint32_t)abs_error * LINE_CURVE_SLOW_STEP_PERCENT_PER_ERR);
    const uint16_t effective_base = (uint16_t)(((uint32_t)base_permille * scale_pct) / 100U);

    /* 中文注释：分段非线性比例项：仅 |err|<=1 保持低 Kp 抑直道摆头，|err|>=2 立刻对超出部分叠加弯道增益强咬线。 */
    int32_t proportional = (int32_t)LINE_CONTROL_KP * error;
    if (abs_error > 1) {
        const int32_t excess = (error > 0) ? (error - 1) : (error + 1);
        proportional += (int32_t)LINE_CONTROL_CURVE_EXTRA_KP * excess;
    }
    const int32_t derivative =
        (int32_t)LINE_CONTROL_KD * ((int32_t)error - previous_error);
    const int32_t raw_correction = (proportional + derivative) / 10;
    /* 中文注释：PD 转向力度按当前基准速度等比例缩放，高速 1000‰ 保持强咬线，低速 600‰ U 形弯柔和防摆头。 */
    const int32_t correction =
        (raw_correction * (int32_t)base_permille) / (int32_t)MOTOR_BASE_DUTY_PERMILLE;

    int32_t left_cmd = (int32_t)effective_base + correction;
    int32_t right_cmd = (int32_t)effective_base - correction;
    if (base_permille > (uint16_t)MOTOR_NORMAL_CURVE_MIN_INNER_PERMILLE) {
        /* 中文注释：小弯/中弯(|err|<=6)保持内轮正向滚动，画丝滑圆弧而非单轮锁死折弯。 */
        if (left_cmd < (int32_t)MOTOR_NORMAL_CURVE_MIN_INNER_PERMILLE) {
            left_cmd = (int32_t)MOTOR_NORMAL_CURVE_MIN_INNER_PERMILLE;
        }
        if (right_cmd < (int32_t)MOTOR_NORMAL_CURVE_MIN_INNER_PERMILLE) {
            right_cmd = (int32_t)MOTOR_NORMAL_CURVE_MIN_INNER_PERMILLE;
        }
    }

    *left_permille = clamp_signed_duty(left_cmd);
    *right_permille = clamp_signed_duty(right_cmd);
}
