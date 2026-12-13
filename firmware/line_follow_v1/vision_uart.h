#ifndef LINE_FOLLOW_VISION_UART_H
#define LINE_FOLLOW_VISION_UART_H

#include <stdint.h>

#define VISION_FLAG_LINE_VALID     (1U << 0)
#define VISION_FLAG_OBS_VALID      (1U << 1)
#define VISION_FLAG_SHARP_CURVE    (1U << 2)
#define VISION_FLAG_STRAIGHT_AHEAD (1U << 3)
#define VISION_FLAG_FINISH_T       (1U << 4)

#define VISION_FLAG_WARN          (1U << 5)
#define VISION_FLAG_UNCERTAIN     (1U << 6)
#define VISION_FLAG_V32           (1U << 7)

typedef struct {
    uint8_t track_id;
    uint32_t bytes, pc11_edges, pc10_edges;
    uint32_t gaps, duplicates, ore, framing, overflow, max_gap_ms, invalid;
    uint8_t valid;
    uint8_t seq;
    uint8_t flags;
    int8_t curve_hint;
    int8_t obs_offset;
    uint8_t obs_dist_cm;
    uint8_t obs_width_pct;
    uint8_t confidence;
    uint32_t rx_ok_count;
    uint32_t rx_crc_err_count;
    uint32_t last_rx_ms;
} VisionTelemetry;

void vision_uart_init(void);
void vision_uart_poll(uint32_t now_ms);
const VisionTelemetry *vision_uart_get_state(uint32_t now_ms, uint8_t *is_fresh);

#endif
