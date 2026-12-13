/* Mac 上只替换硬件接口，直接调用固件的每周期控制函数。 */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#define main embedded_main
#include "../firmware/line_follow_v1/main.c"
#undef main

static uint32_t clock_ms;
static int pressed, healthy = 1, stopped, driving, step = 60, failure, hazard;
static RunState state;
static VisionTelemetry frame;
void board_init(void) {}
void encoder_init(void) {}
void encoder_poll(void) {}
void vision_uart_init(void) {}
void vision_uart_poll(uint32_t ms) {(void)ms;}
void line_sensor_init(void) {}
void motor_driver_init_safe(void) {}
void board_led_set(uint8_t b) {(void)b;}
uint32_t board_millis(void) {return clock_ms;}
uint32_t board_tx_drops(void) {return 0;}
uint8_t board_start_button_pressed(void) {return pressed;}
void board_log_text(const char *s) {fputs(s,stdout);}
void board_log_u32(uint32_t v) {printf("%u",v);}
void board_log_i32(int32_t v) {printf("%d",v);}
void board_log_hex8(uint8_t v) {printf("%02X",v);}
void motor_coast(void) {driving=0;}
void motor_brake_hold(void) {driving=0;}
void motor_brake_latched(void) {stopped=1;driving=0;}
void motor_drive_signed(int16_t *l,int16_t *r) {
    assert(!stopped && moving(state));
    assert(*l>=0 && *r>=0 && *l<=CAPTURE_PEAK_PWM && *r<=CAPTURE_PEAK_PWM);
    driving=1;
}
void encoder_delta(int16_t *l,int16_t *r) {*l=*r=step;}
const char *line_sensor_stage_name(LineSensorStage s) {(void)s;return "read";}
const char *line_sensor_result_name(LineSensorResult s) {(void)s;return "failure";}
LineSensorResult line_sensor_read(uint8_t *r, LineSensorStage *s) {
    (void)r;(void)s;return LINE_SENSOR_OK;
}
const VisionTelemetry *vision_uart_get_state(uint32_t now,uint8_t *fresh) {
    (void)now;*fresh=healthy;return &frame;
}
static void run(int n,int button,uint8_t raw) {
    pressed=button;
    while(n--) {
        clock_ms+=25;
        if(healthy) {
            frame.valid=1;frame.last_rx_ms=clock_ms;
            frame.flags=hazard ? 0xA3 : 0x81;
            frame.track_id=hazard ? 9 : 0;
            frame.obs_dist_cm=hazard ? 12 : 255;
            frame.obs_offset=hazard ? -50 : 0;
            frame.obs_width_pct=hazard ? 25 : 0;
            frame.curve_hint=hazard ? 95 : 0;
            frame.confidence=95;
            frame.rx_ok_count++;frame.seq++;
        }
        capture_cycle(&state,raw,failure ? LINE_SENSOR_NACK : LINE_SENSOR_OK,
                      LINE_SENSOR_STAGE_DATA_READ,clock_ms);
    }
}
int main(int argc,char **argv) {
    assert(argc==2);
    const char *test=argv[1];
    hazard=strcmp(test,"clear")!=0;
    run(10,1,0);
    assert(state==STATE_READY && !driving);
    run(4,0,0);
    run(4,1,0xFF);
    assert(state==STATE_READY && !driving);
    run(4,0,0);
    if(!strcmp(test,"no_t")) {
        run(4,1,0xC3);run(105,0,0xC3);
        assert(state==STATE_FAULT_START && stopped);return 0;
    }
    run(4,1,0);
    assert(state==STATE_START_CLEAR_T);
    run(4,0,0xC3);
    assert(state==STATE_FOLLOW && driving);
    run(42,0,0xC3);run(3,0,0xF0);run(3,0,0x0F);
    if(!strcmp(test,"abort")) {run(3,1,0xC3);assert(state==STATE_ABORTED);}
    else if(!strcmp(test,"uart")) {healthy=0;run(1,0,0xC3);assert(state==STATE_FAULT_VISION);}
    else if(!strcmp(test,"i2c")) {failure=1;run(1,0,0xC3);assert(state==STATE_FAULT_SENSOR);}
    else if(!strcmp(test,"loss")) {run(4,0,0xFF);assert(state==STATE_FAULT_LINE);}
    else if(!strcmp(test,"encoder")) {step=0;run(24,0,0xC3);assert(state==STATE_FAULT_ENCODER);}
    else if(!strcmp(test,"timeout")) {run(3001,0,0xC3);assert(state==STATE_TIMEOUT);}
    else {
        if(!strcmp(test,"early")) run(2,0,0);
        else {run(720,0,0xC3);run(2,0,0x07);}
        assert(state==STATE_FINISHED);
    }
    assert(stopped && !driving);
    RunState terminal=state;
    run(5,0,0xC3);run(6,1,0);
    assert(state==terminal && !driving);
    return 0;
}
