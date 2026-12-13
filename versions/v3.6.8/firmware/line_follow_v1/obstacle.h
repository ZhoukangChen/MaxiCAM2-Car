#pragma once
#include "vision_uart.h"

typedef struct {
    int16_t dl, dr;
    uint32_t speed, limit;
    uint8_t line_ok, slow, stop, confirmed, quiet, votes, id;
    int8_t direction;
    const char *reason;
} Obstacle;

void obstacle_update(Obstacle *o, const VisionTelemetry *v, uint8_t fresh, uint32_t now);
void obstacle_lock(Obstacle *o, uint32_t now);
uint8_t obstacle_can_turn(Obstacle *o, const VisionTelemetry *v, uint32_t now);
void obstacle_passed(uint32_t now);
