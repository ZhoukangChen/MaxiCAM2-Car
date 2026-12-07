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

LineEstimate line_estimate_from_raw(uint8_t raw)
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
            const int32_t weight = ((int32_t)sensor * 2) - 7;
            weighted_sum += weight;
            estimate.black_count++;
        }
    }

    estimate.valid = (uint8_t)(estimate.black_count != 0U);
    estimate.position = estimate.valid != 0U
        ? (int16_t)(weighted_sum / estimate.black_count)
        : 0;
    return estimate;
}

uint8_t line_is_start_t_marker(const LineEstimate *estimate)
{
    return (uint8_t)(estimate->black_count >= LINE_START_T_MIN_BLACK_CHANNELS);
}

uint8_t line_is_finish_t_marker(const LineEstimate *estimate)
{
    /* 中文注释：终点只认八路传感器真实原始采样全黑，不让 L2 补位触发停车。 */
    return (uint8_t)(estimate->raw_black_count ==
                     LINE_FINISH_T_REQUIRED_RAW_BLACK_CHANNELS);
}

static uint16_t clamp_duty(int32_t value)
{
    if (value < 0) return 0U;
    if (value > (int32_t)MOTOR_MAX_DUTY_PERMILLE) {
        return MOTOR_MAX_DUTY_PERMILLE;
    }
    return (uint16_t)value;
}

void line_control_duty(int16_t error, int16_t previous_error,
                       uint16_t base_permille,
                       uint16_t *left_permille, uint16_t *right_permille)
{
    /* 中文注释：偏差正值表示黑线在车体右侧，因此左轮加速、右轮减速向右转。 */
    const int32_t proportional = (int32_t)LINE_CONTROL_KP * error;
    const int32_t derivative =
        (int32_t)LINE_CONTROL_KD * ((int32_t)error - previous_error);
    const int32_t correction = (proportional + derivative) / 10;

    *left_permille = clamp_duty((int32_t)base_permille + correction);
    *right_permille = clamp_duty((int32_t)base_permille - correction);
}
