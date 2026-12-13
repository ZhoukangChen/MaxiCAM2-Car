#include "obstacle.h"
#include "config.h"
#include "encoder.h"

static uint32_t prev_ms, last_l, last_r, last_warn, passed_ms, last_rx, brake_ms;
static uint8_t prev_id, passed_id, locked_id, enc_ok, post_votes;
static int8_t locked_dir;
static uint8_t locked_dist, clear_votes, switch_votes, switch_id;
static uint32_t checked;
static uint8_t near_votes, locked_confirmed, edge_votes, edge_dist;
static int8_t edge_dir;
static uint32_t edge_rx, edge_ms;
static int32_t magnitude(int32_t x);
static int8_t vote_dir;
static int8_t path_votes[5], locked_path;
static uint8_t path_id, cursor, path_break;
static uint32_t path_ms[5], path_rx;

/* 只保存有路线参照的已确认帧。未知帧的偏移可能相对画面中心。 */
static int8_t path_history(const Obstacle *o, const VisionTelemetry *v, uint32_t now)
{
    if (!o->id || path_id != o->id) {
        path_id = o->id;
        for (int i=0;i<5;i++) path_votes[i]=0;
    }
    if (o->confirmed && (v->flags & VISION_FLAG_LINE_VALID) &&
        !(v->flags & VISION_FLAG_UNCERTAIN) && v->rx_ok_count != path_rx &&
        magnitude(v->obs_offset) >= OBS_SIDE_DEADBAND) {
        path_rx = v->rx_ok_count;
        path_votes[cursor] = o->direction;
        path_ms[cursor] = v->last_rx_ms;
        cursor = (cursor + 1U) % 5U;
    }
    int score = 0;
    for (int i=0;i<5;i++)
        if (now-path_ms[i] <= PATH_MEMORY_MS) score += path_votes[i];
    return score >= PATH_MIN_VOTES ? 1 : score <= -PATH_MIN_VOTES ? -1 : 0;
}
static int32_t magnitude(int32_t x) { return x < 0 ? -x : x; }

void obstacle_update(Obstacle *o, const VisionTelemetry *v, uint8_t fresh, uint32_t now)
{
    encoder_delta(&o->dl, &o->dr);
    uint32_t dt = now - prev_ms;
    prev_ms = now;
    if (magnitude(o->dl) > OBS_QUIET_TICKS) last_l = now;
    if (magnitude(o->dr) > OBS_QUIET_TICKS) last_r = now;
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
    static uint8_t edge_streak;
    if (!o->id) edge_streak = 0U;
    if (o->id && v->rx_ok_count != last_rx) {
        if (o->votes < 255U) o->votes++;
        if (edge_streak < 255U) edge_streak++;
    }
    last_rx = v->rx_ok_count;
    prev_id = o->id;
    if (o->id) last_warn = now;
    o->slow = last_warn && now - last_warn <= OBS_WARN_HOLD_MS;
    o->confirmed = o->votes >= 2U && (v->flags & VISION_FLAG_OBS_VALID);
    o->direction = v->obs_offset >= 0 ? -1 : 1;
    (void)path_history(o,v,now);
    o->stop = 0U;
    if (passed_id && now - passed_ms >= AVOID_COOLDOWN_MS) passed_id = 0U;
    if (!fresh) o->reason = "stale";
    else if (!o->id) o->reason = o->slow ? "hold" : "clear";
    else if (o->id == passed_id && v->obs_dist_cm > OBS_MIN_CLEAR_CM) o->reason = "passed";
    else if (v->obs_dist_cm > o->limit) o->reason = "approach";
    else if ((v->flags & VISION_FLAG_UNCERTAIN) && v->obs_width_pct <= 7U &&
             magnitude(v->obs_offset) >= 90 && edge_streak == 1U) {
        /* 旧帧 9515 为单帧角落黄印。保持限速，仅同一目标的第一票暂缓。 */
        o->reason = "edge_verify";
    }
    else if (o->confirmed) { o->stop = 1U; o->reason = "brake"; }
    else {
        /* 未确认只有减速权和紧急停车权。给普通首帧留出一次确认机会。 */
        o->stop = v->obs_dist_cm <= OBS_MIN_CLEAR_CM ||
                  v->obs_dist_cm + 4U <= o->limit;
        o->reason = o->stop ? "urgent" : "verify";
    }
}

void obstacle_lock(Obstacle *o, uint32_t now)
{
    locked_id = o->id;
    locked_confirmed = o->confirmed;
    path_break = 0;
    locked_path = path_history(o,vision_uart_get_state(now, &(uint8_t){0}),now);
    edge_votes = 0;
    locked_dir = o->direction;
    locked_dist = vision_uart_get_state(now, &(uint8_t){0})->obs_dist_cm;
    clear_votes = switch_votes = switch_id = 0;
    brake_ms = now;
    enc_ok = last_l && last_r && now - last_l <= OBS_ENCODER_MAX_AGE_MS &&
             now - last_r <= OBS_ENCODER_MAX_AGE_MS;
    o->quiet = post_votes = near_votes = 0U;
}

uint8_t obstacle_can_turn(Obstacle *o, const VisionTelemetry *v, uint32_t now)
{
    static uint32_t counted;
    /* 同一侧障停稳后按新帧复核，避免在 13 cm 处一直等距离自行增加。 */
    if (o->id != locked_id || (o->confirmed && o->direction != locked_path))
        path_break = 1;
    const uint8_t near = v->obs_dist_cm < OBS_MIN_CLEAR_CM;
    if (vote_dir != o->direction) {
        vote_dir = o->direction;
        post_votes = near_votes = 0U;
    }
    if (!near) near_votes = 0;
    if (o->id) clear_votes = 0;
    if (o->id == locked_id || o->quiet < OBS_QUIET_SAMPLES) switch_votes = 0;
    if (o->quiet < OBS_QUIET_SAMPLES) clear_votes = 0;
    /* 车轮静止、下视仍在线，沿用刹车前的目标身份，重新评估车身侧向。
     * 不把单个 UNCERTAIN 帧当成障碍确认，也不借用其他编号的票。 */
    const uint8_t edge = locked_confirmed && o->line_ok && o->id &&
        o->id == locked_id && !o->confirmed &&
        (v->flags & VISION_FLAG_WARN) && (v->flags & VISION_FLAG_UNCERTAIN) &&
        magnitude(v->obs_offset) >= EDGE_OFFSET_MIN &&
        v->obs_dist_cm >= EDGE_MIN_CM && v->obs_dist_cm <= OBS_MAX_CLEAR_CM &&
        magnitude((int)locked_dist-v->obs_dist_cm) <= EDGE_MAX_DROP_CM &&
        v->obs_width_pct >= EDGE_WIDTH_MIN && v->obs_width_pct <= EDGE_WIDTH_MAX;
    if (!edge || !enc_ok || o->quiet < OBS_QUIET_SAMPLES ||
        edge_dir != o->direction || now-edge_ms > EDGE_FRAME_GAP_MS ||
        magnitude((int)v->obs_dist_cm-edge_dist) > EDGE_JITTER_CM) edge_votes = 0;
    if (!enc_ok) o->reason = "encoder";
    else if (now - brake_ms < AVOID_SIN_BRAKE_MS || o->quiet < OBS_QUIET_SAMPLES ||
             (int32_t)(v->last_rx_ms - brake_ms) < (int32_t)AVOID_SIN_BRAKE_MS)
        o->reason = "settle";
    else if (edge) {
        if (edge_rx != v->rx_ok_count) {
            edge_rx = v->rx_ok_count;
            edge_ms = now;
            edge_dir = o->direction;
            if (!edge_votes) edge_dist = v->obs_dist_cm;
            if (edge_votes < EDGE_RECHECK_FRAMES) edge_votes++;
        }
        clear_votes = post_votes = near_votes = 0;
        counted = v->rx_ok_count;
        o->reason = edge_votes >= EDGE_RECHECK_FRAMES ? "edge_turn" : "edge_check";
        if (edge_votes >= EDGE_RECHECK_FRAMES && locked_path && !path_break &&
            path_history(o,v,now) == locked_path) {
            o->direction = locked_path;
            o->reason = "history_turn";
        }
        return edge_votes >= EDGE_RECHECK_FRAMES;
    }
    else if (!o->id || o->id != locked_id || !o->confirmed) {
        /* 只有停稳且接收新帧时，才允许清空误报或重新关联同侧目标。 */
        if (checked != v->rx_ok_count) {
            checked = v->rx_ok_count;
            if (!o->id && !(v->flags & VISION_FLAG_WARN) &&
                (v->flags & VISION_FLAG_LINE_VALID) && v->confidence >= VISION_CONF_MIN) {
                if (clear_votes < 255U) clear_votes++;
            } else clear_votes = 0;
            if (o->confirmed && o->direction == locked_dir &&
                magnitude((int)v->obs_dist_cm - locked_dist) <= 7 &&
                magnitude(v->obs_offset) >= OBS_SIDE_DEADBAND) {
                if (switch_id != o->id) { switch_id = o->id; switch_votes = 0; }
                if (++switch_votes >= 2U) locked_id = o->id;
            } else switch_votes = 0;
        }
        o->reason = o->id && o->id == locked_id ? "unconfirmed" : "lost_id";
        if (clear_votes >= CLEAR_AGAIN_FRAMES && !o->id && locked_dist > OBS_MIN_CLEAR_CM) {
            o->reason = "clear_again";
            return 2U;
        }
    }
    /* 同一目标在停稳后可纠正初选方向，换侧必须重新累计不同帧。 */
    else if (magnitude(v->obs_offset) < OBS_SIDE_DEADBAND ||
             (o->direction != locked_dir && (!(v->flags & VISION_FLAG_LINE_VALID) ||
              (v->flags & VISION_FLAG_UNCERTAIN) || v->confidence < VISION_CONF_MIN)))
        o->reason = "side";
    else if (near && (v->obs_dist_cm < NEAR_MIN_CM ||
             magnitude(v->obs_offset) < NEAR_OFFSET_MIN ||
             !v->obs_width_pct || v->obs_width_pct > NEAR_WIDTH_MAX ||
             !(v->flags & VISION_FLAG_LINE_VALID) || (v->flags & VISION_FLAG_UNCERTAIN) ||
             v->confidence < VISION_CONF_MIN)) o->reason = "too_close";
    else if (near) {
        post_votes = 0;
        if (counted != v->rx_ok_count) {
            counted = v->rx_ok_count;
            if (near_votes < NEAR_FRAMES) near_votes++;
        }
        o->reason = near_votes >= NEAR_FRAMES ? "near_turn" : "near_check";
        return near_votes >= NEAR_FRAMES;
    }
    else if (v->obs_dist_cm > OBS_MAX_CLEAR_CM) o->reason = "too_far";
    else {
        if (counted != v->rx_ok_count) {
            post_votes++;
            counted = v->rx_ok_count;
        }
        o->reason = post_votes >= 2U ? "turn" : "recheck";
        return post_votes >= 2U;
    }
    near_votes = post_votes = 0U;
    counted = v->rx_ok_count;
    return 0U;
}

void obstacle_passed(uint32_t now)
{
    passed_id = locked_id;
    passed_ms = now;
}
