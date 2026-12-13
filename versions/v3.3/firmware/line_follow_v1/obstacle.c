#include "obstacle.h"
#include "config.h"
#include "encoder.h"

static uint32_t prev_ms, last_warn, last_rx;
static uint8_t prev_id;
static int32_t magnitude(int32_t x) { return x < 0 ? -x : x; }

void obstacle_update(Obstacle *o, const VisionTelemetry *v, uint8_t fresh, uint32_t now)
{
    encoder_delta(&o->dl, &o->dr);
    uint32_t dt = now - prev_ms;
    prev_ms = now;
    if (magnitude(o->dl) <= OBS_QUIET_TICKS && magnitude(o->dr) <= OBS_QUIET_TICKS) {
        if (o->quiet < 255U) o->quiet++;
    } else o->quiet = 0U;

    /* 根据两轮实际增量计算接近速度。仅补偿尚未计入框底距离的时间。 */
    int32_t sum = (int32_t)o->dl + o->dr;
    uint32_t speed = (sum > 0 && dt && dt <= 200U)
        ? (uint32_t)sum * 500U / (dt * OBS_TICKS_PER_CM) : 0U;
    if (speed > 200U) speed = 200U;
    o->speed = (o->speed + speed * 2U + 1U) / 3U;
    int32_t age = (int32_t)(now - v->last_rx_ms);
    uint32_t delay = OBS_PIPELINE_MS + ((fresh && age > 0) ? (uint32_t)age : 0U);
    o->limit = OBS_STOP_CLEARANCE_CM + (o->speed * delay + 999U) / 1000U
        + o->speed * o->speed / (2U * OBS_DECEL_CM_S2);
    if (o->limit < OBS_MIN_BRAKE_CM) o->limit = OBS_MIN_BRAKE_CM;
    if (o->limit > OBS_MAX_BRAKE_CM) o->limit = OBS_MAX_BRAKE_CM;

    o->id = fresh ? v->track_id : 0U;
    if (!o->id || o->id != prev_id) o->votes = 0U;
    if (o->id && v->rx_ok_count != last_rx && o->votes < 255U) o->votes++;
    last_rx = v->rx_ok_count;
    prev_id = o->id;
    if (o->id) last_warn = now;
    o->slow = last_warn && now - last_warn <= OBS_WARN_HOLD_MS;
    o->confirmed = o->votes >= 2U && (v->flags & VISION_FLAG_OBS_VALID);
    o->direction = v->obs_offset >= 0 ? -1 : 1;
    o->stop = 0U;
    if (!fresh) o->reason = "stale";
    else if (!o->id) o->reason = o->slow ? "hold" : "clear";
    else if (v->obs_dist_cm > o->limit) o->reason = "approach";
    else if (o->confirmed) { o->stop = 1U; o->reason = "brake"; }
    else {
        /* 未确认只有减速权和紧急停车权。给普通首帧留出一次确认机会。 */
        o->stop = v->obs_dist_cm <= OBS_MIN_CLEAR_CM ||
                  v->obs_dist_cm + 4U <= o->limit;
        o->reason = o->stop ? "urgent" : "verify";
    }
}
