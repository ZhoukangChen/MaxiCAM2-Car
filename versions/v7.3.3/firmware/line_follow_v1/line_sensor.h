#ifndef LINE_FOLLOW_SENSOR_H
#define LINE_FOLLOW_SENSOR_H

#include <stdint.h>

typedef enum {
    LINE_SENSOR_OK = 0,
    LINE_SENSOR_NACK,
    LINE_SENSOR_TIMEOUT,
    LINE_SENSOR_BUS_ERROR,
    LINE_SENSOR_BUS_BUSY
} LineSensorResult;

typedef enum {
    LINE_SENSOR_STAGE_IDLE = 0,
    LINE_SENSOR_STAGE_START_WRITE,
    LINE_SENSOR_STAGE_ADDRESS_WRITE,
    LINE_SENSOR_STAGE_REGISTER_WRITE,
    LINE_SENSOR_STAGE_STOP_WRITE,
    LINE_SENSOR_STAGE_START_READ,
    LINE_SENSOR_STAGE_ADDRESS_READ,
    LINE_SENSOR_STAGE_DATA_READ,
    LINE_SENSOR_STAGE_STOP_READ
} LineSensorStage;

void line_sensor_init(void);
LineSensorResult line_sensor_read(uint8_t *raw, LineSensorStage *failed_stage);
const char *line_sensor_result_name(LineSensorResult result);
const char *line_sensor_stage_name(LineSensorStage stage);

#endif
