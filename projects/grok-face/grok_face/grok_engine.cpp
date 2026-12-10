#include "grok_engine.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace grok {

namespace {

static constexpr float kPi = 3.14159265358979323846f;

static inline float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline float lerpf(float a, float b, float t) {
    return a + (b - a) * t;
}

static inline float smoothstep(float e0, float e1, float x) {
    float t = clampf((x - e0) / (e1 - e0), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

static inline uint16_t pack_rgb565(uint8_t r, uint8_t g, uint8_t b, bool swap_be) {
    uint16_t c = (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
    if (swap_be) {
        c = (uint16_t)((c >> 8) | (c << 8));
    }
    return c;
}

static inline uint16_t pack_rgb565_dither(float rf, float gf, float bf, int x, int y, bool swap_be) {
    static constexpr float kBayer[4] = {-0.375f, 0.125f, 0.375f, -0.125f};
    float d = kBayer[((y & 1) << 1) | (x & 1)];
    uint8_t r = (uint8_t)clampf(rf + d * 8.0f, 0.0f, 255.0f);
    uint8_t g = (uint8_t)clampf(gf + d * 4.0f, 0.0f, 255.0f);
    uint8_t b = (uint8_t)clampf(bf + d * 8.0f, 0.0f, 255.0f);
    return pack_rgb565(r, g, b, swap_be);
}
static inline float sd_rounded_box(float px, float py, float hx, float hy, float r) {
    float qx = fabsf(px) - (hx - r);
    float qy = fabsf(py) - (hy - r);
    float ox = qx > 0.0f ? qx : 0.0f;
    float oy = qy > 0.0f ? qy : 0.0f;
    float m = qx > qy ? qx : qy;
    return sqrtf(ox * ox + oy * oy) + (m < 0.0f ? m : 0.0f) - r;
}

// Distance from point (px, py) to segment (ax, ay)-(bx, by).
static inline float dist_segment(float px, float py, float ax, float ay, float bx, float by) {
    float pax = px - ax, pay = py - ay;
    float bax = bx - ax, bay = by - ay;
    float denom = bax * bax + bay * bay;
    float h = denom > 1e-6f ? clampf((pax * bax + pay * bay) / denom, 0.0f, 1.0f) : 0.0f;
    float dx = pax - bax * h;
    float dy = pay - bay * h;
    return sqrtf(dx * dx + dy * dy);
}

// Fast smooth arched eye distance (6-segment polyline approximation of quadratic Bezier).
struct EyeArc {
    float px[7];
    float py[7];
    float thickness;
    float min_x, max_x, min_y, max_y;
};

static EyeArc build_eye_arc(float cx, float cy, float half_w, float arch_h, float thickness, float cos_r, float sin_r) {
    EyeArc arc;
    arc.thickness = thickness;
    arc.min_x = 1e9f; arc.max_x = -1e9f;
    arc.min_y = 1e9f; arc.max_y = -1e9f;
    // Quadratic Bezier from (-half_w, +arch_h*0.35) through (0, -arch_h) to (+half_w, +arch_h*0.35)
    float x0 = -half_w, y0 = arch_h * 0.38f;
    float x1 = 0.0f,    y1 = -arch_h * 0.92f;
    float x2 = half_w,  y2 = arch_h * 0.38f;
    for (int i = 0; i <= 6; ++i) {
        float t = i / 6.0f;
        float u = 1.0f - t;
        float lx = u * u * x0 + 2.0f * u * t * x1 + t * t * x2;
        float ly = u * u * y0 + 2.0f * u * t * y1 + t * t * y2;
        float wx = cx + lx * cos_r - ly * sin_r;
        float wy = cy + lx * sin_r + ly * cos_r;
        arc.px[i] = wx;
        arc.py[i] = wy;
        if (wx < arc.min_x) arc.min_x = wx;
        if (wx > arc.max_x) arc.max_x = wx;
        if (wy < arc.min_y) arc.min_y = wy;
        if (wy > arc.max_y) arc.max_y = wy;
    }
    float pad = thickness + 3.0f;
    arc.min_x -= pad; arc.max_x += pad;
    arc.min_y -= pad; arc.max_y += pad;
    return arc;
}

static inline float sd_eye_arc(const EyeArc &arc, float x, float y) {
    float d = 1e9f;
    for (int i = 0; i < 6; ++i) {
        float seg = dist_segment(x, y, arc.px[i], arc.py[i], arc.px[i + 1], arc.py[i + 1]);
        if (seg < d) d = seg;
    }
    return d - arc.thickness;
}

}  // namespace

GrokFaceEngine::GrokFaceEngine() {
    EyeStyle s = style_for(grok_ble::EXPR_NEUTRAL);
    sp_gaze_x_.reset(0.0f);
    sp_gaze_y_.reset(0.0f);
    sp_offset_x_.reset(0.0f);
    sp_offset_y_.reset(0.0f);
    sp_roll_.reset(0.0f);
    sp_scale_.reset(1.0f);
    sp_squash_.reset(0.0f);

    sp_w_.reset(s.width);
    sp_h_.reset(s.height);
    sp_curve_.reset(s.curve);
    sp_top_lid_.reset(s.top_lid);
    sp_bot_lid_.reset(s.bot_lid);
    sp_lid_tilt_.reset(s.lid_tilt);
    sp_asym_.reset(s.scale_y_asym);
    sp_blush_.reset(s.blush);
    sp_wink_l_.reset(0.0f);
    sp_wink_r_.reset(0.0f);
    sp_glow_r_.reset((float)s.glow_r);
    sp_glow_g_.reset((float)s.glow_g);
    sp_glow_b_.reset((float)s.glow_b);
}

float GrokFaceEngine::rand_unit() {
    uint32_t x = rng_;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    rng_ = x;
    return (float)(x & 0x00FFFFFFu) / (float)0x01000000u;
}

float GrokFaceEngine::rand_range(float a, float b) {
    return a + (b - a) * rand_unit();
}

EyeStyle GrokFaceEngine::style_for(grok_ble::ExpressionId id) {
    EyeStyle s;
    switch (id) {
        case grok_ble::EXPR_NEUTRAL:
            s.width = 36.0f; s.height = 60.0f; s.curve = 0.0f;
            s.top_lid = 0.0f; s.bot_lid = 0.0f; s.lid_tilt = 0.0f;
            s.scale_y_asym = 1.0f; s.roll_bias = 0.0f; s.blush = 0.0f;
            s.glow_r = 38; s.glow_g = 152; s.glow_b = 255;
            break;
        case grok_ble::EXPR_HAPPY:
            s.width = 48.0f; s.height = 46.0f; s.curve = 1.0f;
            s.top_lid = 0.0f; s.bot_lid = 0.0f; s.lid_tilt = 0.0f;
            s.scale_y_asym = 1.0f; s.roll_bias = 0.0f; s.blush = 0.65f;
            s.glow_r = 255; s.glow_g = 190; s.glow_b = 70;
            break;
        case grok_ble::EXPR_SURPRISED:
            s.width = 46.0f; s.height = 74.0f; s.curve = 0.0f;
            s.top_lid = 0.0f; s.bot_lid = 0.0f; s.lid_tilt = 0.0f;
            s.scale_y_asym = 1.0f; s.roll_bias = 0.0f; s.blush = 0.15f;
            s.glow_r = 100; s.glow_g = 225; s.glow_b = 255;
            break;
        case grok_ble::EXPR_CURIOUS:
            s.width = 38.0f; s.height = 62.0f; s.curve = 0.0f;
            s.top_lid = 0.05f; s.bot_lid = 0.0f; s.lid_tilt = -0.06f;
            s.scale_y_asym = 0.72f; s.roll_bias = 0.17f; s.blush = 0.10f;
            s.glow_r = 65; s.glow_g = 220; s.glow_b = 210;
            break;
        case grok_ble::EXPR_ANGRY:
            s.width = 42.0f; s.height = 54.0f; s.curve = 0.0f;
            s.top_lid = 0.34f; s.bot_lid = 0.08f; s.lid_tilt = 0.42f;
            s.scale_y_asym = 1.0f; s.roll_bias = 0.0f; s.blush = 0.0f;
            s.glow_r = 255; s.glow_g = 62; s.glow_b = 52;
            break;
        case grok_ble::EXPR_DROWSY:
            s.width = 40.0f; s.height = 52.0f; s.curve = 0.0f;
            s.top_lid = 0.56f; s.bot_lid = 0.12f; s.lid_tilt = -0.14f;
            s.scale_y_asym = 1.0f; s.roll_bias = -0.07f; s.blush = 0.0f;
            s.glow_r = 138; s.glow_g = 112; s.glow_b = 255;
            break;
        case grok_ble::EXPR_RECOIL:
            s.width = 40.0f; s.height = 64.0f; s.curve = 0.0f;
            s.top_lid = 0.14f; s.bot_lid = 0.14f; s.lid_tilt = -0.26f;
            s.scale_y_asym = 1.0f; s.roll_bias = -0.08f; s.blush = 0.0f;
            s.glow_r = 120; s.glow_g = 175; s.glow_b = 255;
            break;
        case grok_ble::EXPR_PROTECT:
            s.width = 40.0f; s.height = 62.0f; s.curve = 0.0f;
            s.top_lid = 0.0f; s.bot_lid = 0.0f; s.lid_tilt = 0.0f;
            s.scale_y_asym = 1.0f; s.roll_bias = 0.12f; s.blush = 0.25f;
            s.glow_r = 255; s.glow_g = 135; s.glow_b = 185;
            break;
        case grok_ble::EXPR_EXCITED:
            s.width = 52.0f; s.height = 54.0f; s.curve = 1.0f;
            s.top_lid = 0.0f; s.bot_lid = 0.0f; s.lid_tilt = 0.0f;
            s.scale_y_asym = 1.0f; s.roll_bias = 0.0f; s.blush = 0.90f;
            s.glow_r = 255; s.glow_g = 110; s.glow_b = 210;
            break;
        default:
            break;
    }
    return s;
}

void GrokFaceEngine::set_expression(grok_ble::ExpressionId expr) {
    if ((uint8_t)expr >= grok_ble::EXPR_COUNT) return;
    if (expr != expr_) {
        expr_ = expr;
        // Expressive micro-pop on transition (like Grok Bot's squash/scale beat)
        sp_scale_.vel += 1.4f;
        sp_squash_.vel -= 1.2f;
    }
    idle_s_ = 0.0f;
    drowsy_dip_t_ = -1.0f;
}

void GrokFaceEngine::next_expression() {
    uint8_t n = ((uint8_t)expr_ + 1u) % grok_ble::EXPR_COUNT;
    set_expression(static_cast<grok_ble::ExpressionId>(n));
}

void GrokFaceEngine::prev_expression() {
    uint8_t p = ((uint8_t)expr_ + grok_ble::EXPR_COUNT - 1u) % grok_ble::EXPR_COUNT;
    set_expression(static_cast<grok_ble::ExpressionId>(p));
}

void GrokFaceEngine::trigger_blink() {
    blink_phase_ = 0.0f;
    idle_s_ = 0.0f;
}

void GrokFaceEngine::trigger_nod() {
    nod_t_ = 0.0f;
    sp_squash_.vel += 2.2f;
    idle_s_ = 0.0f;
    drowsy_dip_t_ = -1.0f;
}

void GrokFaceEngine::trigger_bounce_wiggle() {
    wiggle_t_ = 0.0f;
    sp_scale_.vel += 2.6f;
    sp_squash_.vel -= 2.4f;
    idle_s_ = 0.0f;
    drowsy_dip_t_ = -1.0f;
}

void GrokFaceEngine::trigger_center_home() {
    servo_yaw_ = 0.0f;
    servo_pitch_ = 18.0f;
    idle_gaze_x_ = 0.0f;
    idle_gaze_y_ = 0.0f;
    idle_roll_ = 0.0f;
    trigger_blink();
}

void GrokFaceEngine::update(const ControlInput &in, float dt) {
    dt = clampf(dt, 0.001f, 0.05f);
    time_s_ += dt;

    bool stick_active = (fabsf(in.pan_x) > 0.06f) || (fabsf(in.tilt_y) > 0.06f) ||
                        (fabsf(in.gaze_x) > 0.06f) || (fabsf(in.gaze_y) > 0.06f) ||
                        in.wink_left || in.wink_right || in.head_touched || in.screen_touched;
    if (stick_active) {
        idle_s_ = 0.0f;
        drowsy_dip_t_ = -1.0f;
    } else {
        idle_s_ += dt;
    }

    // Head touch -> joyful purr/happy squash
    if (in.head_touched) {
        pet_timer_ = 1.4f;
    } else if (pet_timer_ > 0.0f) {
        pet_timer_ = std::max(0.0f, pet_timer_ - dt);
    }

    // Screen-touch eye protection with hysteresis (enter <44px, release >66px)
    if (in.screen_touched && in.screen_touch_x >= 0 && in.screen_touch_y >= 0) {
        float dl = hypotf((float)in.screen_touch_x - last_lx_, (float)in.screen_touch_y - last_ly_);
        float dr = hypotf((float)in.screen_touch_x - last_rx_, (float)in.screen_touch_y - last_ry_);
        if (touch_protect_eye_ == 0) {
            if (dl < 44.0f && dl <= dr) touch_protect_eye_ = 1;
            else if (dr < 44.0f) touch_protect_eye_ = 2;
        } else if (touch_protect_eye_ == 1) {
            if (dl > 66.0f) touch_protect_eye_ = 0;
        } else if (touch_protect_eye_ == 2) {
            if (dr > 66.0f) touch_protect_eye_ = 0;
        }
    } else {
        touch_protect_eye_ = 0;
    }

    // Physical servo integration from Left Stick (rate-controlled smooth pan/tilt)
    if (fabsf(in.pan_x) > 0.06f) {
        // Left stick right (+X) turns head right (-yaw or +yaw depending on servo mount; tuned for facing viewer)
        servo_yaw_ = clampf(servo_yaw_ - in.pan_x * 95.0f * dt, -72.0f, 72.0f);
    }
    if (fabsf(in.tilt_y) > 0.06f) {
        // Left stick up (+Y) tilts head up (+pitch)
        servo_pitch_ = clampf(servo_pitch_ + in.tilt_y * 75.0f * dt, 4.0f, 64.0f);
    }

    // Organic idle choreography (weighted Grok Bot clips when not manual and idle > 1.8s)
    if (!manual_mode_ && !stick_active && idle_s_ > 1.8f && pet_timer_ <= 0.0f) {
        // After 38s inactivity: brief 1.6s drowsy dip then shake awake (no permanent sleep)
        if (idle_s_ > 38.0f && drowsy_dip_t_ < 0.0f) {
            drowsy_dip_t_ = 0.0f;
            idle_s_ = 6.0f;  // reset inactivity counter so it only happens periodically
        }

        idle_clip_timer_ -= dt;
        if (idle_clip_timer_ <= 0.0f && drowsy_dip_t_ < 0.0f) {
            // Weighted selection: 60% Idle_B (subtle glance), 20% Idle_D (curious tilt), 20% Idle_A (playful scan)
            float r = rand_unit();
            if (r < 0.60f) {
                idle_gaze_x_ = rand_range(-0.48f, 0.48f);
                idle_gaze_y_ = rand_range(-0.22f, 0.28f);
                idle_roll_ = -idle_gaze_x_ * 0.09f;
                idle_clip_timer_ = rand_range(2.2f, 3.8f);
            } else if (r < 0.80f) {
                idle_gaze_x_ = rand_range(0.35f, 0.72f) * (rand_unit() < 0.5f ? -1.0f : 1.0f);
                idle_gaze_y_ = rand_range(-0.35f, -0.10f);
                idle_roll_ = (idle_gaze_x_ > 0.0f ? 0.14f : -0.14f);
                idle_clip_timer_ = rand_range(2.6f, 4.0f);
            } else {
                idle_gaze_x_ = rand_range(-0.68f, 0.68f);
                idle_gaze_y_ = rand_range(-0.30f, 0.35f);
                idle_roll_ = rand_range(-0.12f, 0.12f);
                sp_squash_.vel -= 1.0f;
                idle_clip_timer_ = rand_range(1.8f, 2.8f);
            }
            idle_looks_since_wonder_++;
            if (idle_looks_since_wonder_ >= 5) {
                idle_looks_since_wonder_ = 0;
                idle_gaze_x_ = 0.0f;
                idle_gaze_y_ = -0.18f;
                idle_roll_ = 0.0f;
                idle_clip_timer_ = 2.4f;
            }
        }
    } else if (stick_active) {
        idle_gaze_x_ = 0.0f;
        idle_gaze_y_ = 0.0f;
        idle_roll_ = 0.0f;
    }

    // Drowsy dip & wake-up shake progress
    float drowsy_lid_add = 0.0f;
    float drowsy_y_add = 0.0f;
    float drowsy_roll_add = 0.0f;
    if (drowsy_dip_t_ >= 0.0f) {
        drowsy_dip_t_ += dt;
        if (drowsy_dip_t_ < 1.6f) {
            float p = smoothstep(0.0f, 0.45f, drowsy_dip_t_);
            drowsy_lid_add = 0.65f * p;
            drowsy_y_add = 12.0f * p;
            drowsy_roll_add = -0.10f * p;
        } else if (drowsy_dip_t_ < 2.25f) {
            // Wake shake!
            float w = (drowsy_dip_t_ - 1.6f) / 0.65f;
            drowsy_roll_add = sinf(w * 4.0f * kPi) * (1.0f - w) * 0.24f;
            drowsy_lid_add = 0.0f;
        } else {
            drowsy_dip_t_ = -1.0f;
            trigger_blink();
        }
    }

    // Base style (petting temporarily blends into Happy!)
    grok_ble::ExpressionId active_expr = (pet_timer_ > 0.0f) ? grok_ble::EXPR_HAPPY : expr_;
    EyeStyle st = style_for(active_expr);

    // Combine gaze from right stick (primary) + left stick lead + touch + idle
    float target_gx = 0.0f;
    float target_gy = 0.0f;
    float target_ox = 0.0f;
    float target_oy = 0.0f;
    float target_roll = st.roll_bias;
    float target_scale = (active_expr == grok_ble::EXPR_RECOIL) ? 0.88f : 1.0f;
    float target_squash = 0.0f;

    if (fabsf(in.gaze_x) > 0.06f || fabsf(in.gaze_y) > 0.06f) {
        target_gx = clampf(in.gaze_x, -1.0f, 1.0f);
        target_gy = clampf(-in.gaze_y, -1.0f, 1.0f); // stick up (+Y) -> look up (-screen Y)
        target_ox = target_gx * 16.0f;
        target_oy = target_gy * 11.0f;
        target_roll += target_gx * 0.14f;
        if (active_expr == grok_ble::EXPR_RECOIL) {
            // Afraid/recoil leans body AWAY while eyes still look toward stick!
            target_ox = -target_gx * 18.0f;
            target_oy = -target_gy * 10.0f;
        }
    } else if (fabsf(in.pan_x) > 0.06f || fabsf(in.tilt_y) > 0.06f) {
        // Eyes lead the physical neck motion smoothly
        target_gx = clampf(in.pan_x * 0.82f, -1.0f, 1.0f);
        target_gy = clampf(-in.tilt_y * 0.65f, -1.0f, 1.0f);
        target_ox = target_gx * 10.0f;
        target_oy = target_gy * 6.0f;
        target_roll += target_gx * 0.08f;
    } else if (in.screen_touched && in.screen_touch_x >= 0) {
        target_gx = clampf(((float)in.screen_touch_x - 160.0f) / 140.0f, -1.0f, 1.0f);
        target_gy = clampf(((float)in.screen_touch_y - 120.0f) / 110.0f, -1.0f, 1.0f);
        target_ox = target_gx * 10.0f;
        target_oy = target_gy * 7.0f;
    } else if (!manual_mode_) {
        target_gx = idle_gaze_x_;
        target_gy = idle_gaze_y_;
        target_ox = idle_gaze_x_ * 9.0f;
        target_oy = idle_gaze_y_ * 6.0f;
        target_roll += idle_roll_;
    }

    // Subtle organic breathing (squash & vertical micro-bob)
    float breath = sinf(time_s_ * 2.1f);
    target_squash += breath * 0.025f;
    target_oy += breath * 2.2f + drowsy_y_add;
    target_roll += drowsy_roll_add;

    // Excited pulse
    if (active_expr == grok_ble::EXPR_EXCITED || pet_timer_ > 0.0f) {
        float bounce = fabsf(sinf(time_s_ * 7.5f));
        target_oy -= bounce * 8.0f;
        target_squash += (bounce - 0.5f) * 0.14f;
        target_scale += bounce * 0.05f;
    }

    // Action clips: Nod & Bounce-Wiggle (drive BOTH screen tracks AND servo offsets!)
    float servo_yaw_add = 0.0f;
    float servo_pitch_add = 0.0f;
    if (nod_t_ >= 0.0f) {
        nod_t_ += dt;
        constexpr float kNodDur = 0.72f;
        if (nod_t_ < kNodDur) {
            float s = sinf((nod_t_ / kNodDur) * 2.0f * kPi * 2.0f);
            float env = sinf((nod_t_ / kNodDur) * kPi);
            target_oy += s * env * 18.0f;
            target_gy += s * env * 0.35f;
            target_squash += s * env * 0.12f;
            servo_pitch_add = -s * env * 14.0f;
        } else {
            nod_t_ = -1.0f;
        }
    }
    if (wiggle_t_ >= 0.0f) {
        wiggle_t_ += dt;
        constexpr float kWigDur = 1.05f;
        if (wiggle_t_ < kWigDur) {
            float u = wiggle_t_ / kWigDur;
            float env = sinf(u * kPi);
            float sw = sinf(u * 3.0f * 2.0f * kPi);
            float sb = fabsf(sinf(u * 2.0f * 2.0f * kPi));
            target_roll += sw * env * 0.28f;
            target_ox += sw * env * 18.0f;
            target_oy -= sb * env * 16.0f;
            target_squash += (sb - 0.4f) * env * 0.22f;
            target_scale += sb * env * 0.10f;
            servo_yaw_add = sw * env * 22.0f;
            servo_pitch_add += sb * env * 10.0f;
        } else {
            wiggle_t_ = -1.0f;
        }
    }

    // Protective wink logic (only one eye at a time, suppresses normal dual-blink!)
    bool prot_l = in.wink_left || (touch_protect_eye_ == 1) || (active_expr == grok_ble::EXPR_PROTECT && !in.wink_right);
    bool prot_r = (!prot_l) && (in.wink_right || (touch_protect_eye_ == 2));
    if (prot_l) {
        target_roll -= 0.14f;
        target_ox += 8.0f;
    } else if (prot_r) {
        target_roll += 0.14f;
        target_ox -= 8.0f;
    }

    // Automatic organic blinking (suppressed while protecting an eye or in curved-arc Happy/Excited)
    float blink_amt = 0.0f;
    bool suppress_blink = prot_l || prot_r || (st.curve > 0.5f);
    if (!suppress_blink) {
        if (blink_phase_ < 0.0f) {
            blink_timer_ -= dt;
            if (blink_timer_ <= 0.0f) {
                blink_phase_ = 0.0f;
                if (double_blink_pending_) {
                    double_blink_pending_ = false;
                    blink_timer_ = rand_range(2.6f, 5.2f);
                } else if (rand_unit() < 0.22f) {
                    double_blink_pending_ = true;
                    blink_timer_ = 0.16f;
                } else {
                    blink_timer_ = rand_range(2.4f, 5.4f);
                }
            }
        }
    }
    if (blink_phase_ >= 0.0f) {
        blink_phase_ += dt;
        if (blink_phase_ < 0.075f) {
            blink_amt = smoothstep(0.0f, 0.075f, blink_phase_);
        } else if (blink_phase_ < 0.115f) {
            blink_amt = 1.0f;
        } else if (blink_phase_ < 0.22f) {
            blink_amt = 1.0f - smoothstep(0.115f, 0.22f, blink_phase_);
        } else {
            blink_phase_ = -1.0f;
            blink_amt = 0.0f;
        }
    }

    // Step all springs
    sp_gaze_x_.target = clampf(target_gx, -1.0f, 1.0f);
    sp_gaze_y_.target = clampf(target_gy, -1.0f, 1.0f);
    sp_offset_x_.target = target_ox;
    sp_offset_y_.target = target_oy;
    sp_roll_.target = target_roll;
    sp_scale_.target = target_scale;
    sp_squash_.target = target_squash;

    sp_w_.target = st.width;
    sp_h_.target = st.height;
    sp_curve_.target = st.curve;
    sp_top_lid_.target = clampf(st.top_lid + drowsy_lid_add, 0.0f, 0.92f);
    sp_bot_lid_.target = st.bot_lid;
    sp_lid_tilt_.target = st.lid_tilt;
    sp_asym_.target = st.scale_y_asym;
    sp_blush_.target = st.blush;
    sp_wink_l_.target = prot_l ? 1.0f : blink_amt;
    sp_wink_r_.target = prot_r ? 1.0f : blink_amt;
    sp_glow_r_.target = (float)st.glow_r;
    sp_glow_g_.target = (float)st.glow_g;
    sp_glow_b_.target = (float)st.glow_b;

    sp_gaze_x_.step(dt, 140.0f, 18.0f);
    sp_gaze_y_.step(dt, 140.0f, 18.0f);
    sp_offset_x_.step(dt, 120.0f, 16.0f);
    sp_offset_y_.step(dt, 120.0f, 16.0f);
    sp_roll_.step(dt, 110.0f, 15.0f);
    sp_scale_.step(dt, 160.0f, 18.0f);
    sp_squash_.step(dt, 180.0f, 17.0f);

    sp_w_.step(dt, 150.0f, 19.0f);
    sp_h_.step(dt, 150.0f, 19.0f);
    sp_curve_.step(dt, 140.0f, 19.0f);
    sp_top_lid_.step(dt, 130.0f, 18.0f);
    sp_bot_lid_.step(dt, 130.0f, 18.0f);
    sp_lid_tilt_.step(dt, 150.0f, 19.0f);
    sp_asym_.step(dt, 130.0f, 18.0f);
    sp_blush_.step(dt, 60.0f, 13.0f);

    // Winks/blinks are fast and crisp
    sp_wink_l_.step(dt, 420.0f, 34.0f);
    sp_wink_r_.step(dt, 420.0f, 34.0f);
    sp_glow_r_.step(dt, 40.0f, 11.0f);
    sp_glow_g_.step(dt, 40.0f, 11.0f);
    sp_glow_b_.step(dt, 40.0f, 11.0f);

    // Subtle idle servo micro-motion (only when not manual and no sticks held)
    float idle_servo_yaw = (!manual_mode_ && !stick_active) ? (idle_gaze_x_ * 14.0f) : 0.0f;
    float idle_servo_pitch = (!manual_mode_ && !stick_active) ? (-idle_gaze_y_ * 8.0f) : 0.0f;

    servo_cmd_.yaw_deg = clampf(servo_yaw_ + idle_servo_yaw + servo_yaw_add, -75.0f, 75.0f);
    servo_cmd_.pitch_deg = clampf(servo_pitch_ + idle_servo_pitch + servo_pitch_add, 4.0f, 66.0f);
}

RgbColor GrokFaceEngine::ambient_rgb() const {
    RgbColor c;
    float pulse = 0.72f + 0.28f * sinf(time_s_ * 2.6f);
    if (wiggle_t_ >= 0.0f || pet_timer_ > 0.0f) {
        pulse = 1.0f;
    }
    c.r = (uint8_t)clampf(sp_glow_r_.val * pulse, 0.0f, 255.0f);
    c.g = (uint8_t)clampf(sp_glow_g_.val * pulse, 0.0f, 255.0f);
    c.b = (uint8_t)clampf(sp_glow_b_.val * pulse, 0.0f, 255.0f);
    return c;
}

void GrokFaceEngine::render_rgb565(uint16_t *fb, bool byte_swap_for_spi, bool ble_connected, bool wifi_online) const {
    const float cx = kWidth * 0.5f + sp_offset_x_.val;
    const float cy = kHeight * 0.5f + sp_offset_y_.val;

    const float yaw = sp_gaze_x_.val * 0.54f;    // radians
    const float pitch = sp_gaze_y_.val * 0.38f;  // radians
    const float roll = sp_roll_.val;
    const float cos_r = cosf(roll);
    const float sin_r = sinf(roll);

    const float scale = clampf(sp_scale_.val, 0.65f, 1.35f);
    const float sx = scale * (1.0f + clampf(sp_squash_.val, -0.30f, 0.30f));
    const float sy = scale * (1.0f - clampf(sp_squash_.val, -0.30f, 0.30f) * 0.85f);

    // 3D sphere projection for left (-alpha) and right (+alpha) eyes
    constexpr float kSphereR = 122.0f;
    constexpr float kEyeAzim = 0.43f;  // ~24.6 deg separation on sphere
    const float cyaw = cosf(yaw), syaw = sinf(yaw);
    const float cpitch = cosf(pitch), spitch = sinf(pitch);

    struct ProjectedEye {
        float x, y;
        float foreshorten;
        float hx, hy;
        float wink;
        float top_lid;
        float bot_lid;
        float lid_tilt;
        bool use_arc;
        EyeArc arc;
    };

    ProjectedEye eyes[2];
    const float winks[2] = {clampf(sp_wink_l_.val, 0.0f, 1.0f), clampf(sp_wink_r_.val, 0.0f, 1.0f)};
    const float asym_muls[2] = {1.0f, clampf(sp_asym_.val, 0.55f, 1.25f)};
    const float curve_v = clampf(sp_curve_.val, 0.0f, 1.0f);

    for (int i = 0; i < 2; ++i) {
        float az = (i == 0) ? -kEyeAzim : kEyeAzim;
        // Anchor point on unit sphere
        float x0 = sinf(az);
        float y0 = 0.0f;
        float z0 = cosf(az);

        // Rotate by yaw around Y
        float x1 = x0 * cyaw + z0 * syaw;
        float y1 = y0;
        float z1 = -x0 * syaw + z0 * cyaw;

        // Rotate by pitch around X
        float x2 = x1;
        float y2 = y1 * cpitch + z1 * spitch;
        float z2 = -y1 * spitch + z1 * cpitch;

        // Screen offset before roll
        float rx_local = x2 * kSphereR * sx;
        float ry_local = y2 * kSphereR * sy;

        // Apply head roll
        float px = cx + rx_local * cos_r - ry_local * sin_r;
        float py = cy + rx_local * sin_r + ry_local * cos_r;

        float fore = clampf(z2, 0.48f, 1.0f);
        float open_fac = 1.0f - winks[i] * 0.88f;

        ProjectedEye &e = eyes[i];
        e.x = px;
        e.y = py;
        e.foreshorten = fore;
        e.wink = winks[i];
        e.hx = sp_w_.val * 0.5f * fore * sx * (1.0f + winks[i] * 0.16f);
        e.hy = std::max(3.6f, sp_h_.val * 0.5f * asym_muls[i] * sy * open_fac);
        e.top_lid = clampf(sp_top_lid_.val, 0.0f, 0.92f);
        e.bot_lid = clampf(sp_bot_lid_.val, 0.0f, 0.60f);
        e.lid_tilt = (i == 0) ? sp_lid_tilt_.val : -sp_lid_tilt_.val;
        e.use_arc = (curve_v > 0.42f) && (winks[i] < 0.45f);
        if (e.use_arc) {
            float arch_w = sp_w_.val * 0.54f * fore * sx;
            float arch_h = sp_h_.val * 0.42f * sy * smoothstep(0.42f, 0.95f, curve_v);
            float thick = 6.8f * scale * (0.85f + 0.15f * fore);
            e.arc = build_eye_arc(px, py, arch_w, arch_h, thick, cos_r, sin_r);
        }
    }

    last_lx_ = eyes[0].x; last_ly_ = eyes[0].y;
    last_rx_ = eyes[1].x; last_ry_ = eyes[1].y;

    const float gr = clampf(sp_glow_r_.val, 0.0f, 255.0f);
    const float gg = clampf(sp_glow_g_.val, 0.0f, 255.0f);
    const float gb = clampf(sp_glow_b_.val, 0.0f, 255.0f);
    const float blush = clampf(sp_blush_.val, 0.0f, 1.0f);

    // Base deep obsidian background color
    const uint16_t bg_solid = pack_rgb565(6, 9, 17, byte_swap_for_spi);
    for (int i = 0; i < kWidth * kHeight; ++i) {
        fb[i] = bg_solid;
    }

    // Subtle Grok Bot ambient halo glow centered behind the face (only inside bounding circle for speed)
    {
        const float halo_r = 132.0f * scale;
        const float inv_halo_r2 = 1.0f / (halo_r * halo_r);
        int y0 = std::max(0, (int)(cy - halo_r));
        int y1 = std::min(kHeight - 1, (int)(cy + halo_r));
        int x0 = std::max(0, (int)(cx - halo_r));
        int x1 = std::min(kWidth - 1, (int)(cx + halo_r));
        for (int y = y0; y <= y1; ++y) {
            float dy = (float)y - cy;
            float dy2 = dy * dy;
            uint16_t *row = fb + y * kWidth;
            for (int x = x0; x <= x1; ++x) {
                float dx = (float)x - cx;
                float d2 = (dx * dx + dy2) * inv_halo_r2;
                if (d2 >= 1.0f) continue;
                float f = (1.0f - d2);
                f = f * f * 0.20f;
                row[x] = pack_rgb565_dither(6.0f + gr * f, 9.0f + gg * f, 17.0f + gb * f, x, y, byte_swap_for_spi);
            }
        }
    }

    // Soft rosy cheek blush when Happy / Excited / Petted
    if (blush > 0.04f) {
        for (int i = 0; i < 2; ++i) {
            float bx = eyes[i].x + (i == 0 ? -12.0f : 12.0f);
            float by = eyes[i].y + 38.0f * sy;
            float brx = 24.0f * sx;
            float bry = 13.0f * sy;
            int y0 = std::max(0, (int)(by - bry));
            int y1 = std::min(kHeight - 1, (int)(by + bry));
            int x0 = std::max(0, (int)(bx - brx));
            int x1 = std::min(kWidth - 1, (int)(bx + brx));
            for (int y = y0; y <= y1; ++y) {
                float ny = ((float)y - by) / bry;
                uint16_t *row = fb + y * kWidth;
                for (int x = x0; x <= x1; ++x) {
                    float nx = ((float)x - bx) / brx;
                    float d2 = nx * nx + ny * ny;
                    if (d2 >= 1.0f) continue;
                    float a = (1.0f - d2) * (1.0f - d2) * blush * 0.42f;
                    uint16_t prev = row[x];
                    if (byte_swap_for_spi) prev = (uint16_t)((prev >> 8) | (prev << 8));
                    float pr = (float)((prev >> 8) & 0xF8);
                    float pg = (float)((prev >> 3) & 0xFC);
                    float pb = (float)((prev << 3) & 0xF8);
                    uint8_t r = (uint8_t)clampf(lerpf(pr, 255.0f, a), 0.0f, 255.0f);
                    uint8_t g = (uint8_t)clampf(lerpf(pg, 92.0f, a), 0.0f, 255.0f);
                    uint8_t b = (uint8_t)clampf(lerpf(pb, 138.0f, a), 0.0f, 255.0f);
                    row[x] = pack_rgb565(r, g, b, byte_swap_for_spi);
                }
            }
        }
    }

    // Render each eye with crisp anti-aliasing + subtle outer bloom
    for (int i = 0; i < 2; ++i) {
        const ProjectedEye &e = eyes[i];
        int x0, x1, y0, y1;
        if (e.use_arc) {
            x0 = std::max(0, (int)floorf(e.arc.min_x - 6.0f));
            x1 = std::min(kWidth - 1, (int)ceilf(e.arc.max_x + 6.0f));
            y0 = std::max(0, (int)floorf(e.arc.min_y - 6.0f));
            y1 = std::min(kHeight - 1, (int)ceilf(e.arc.max_y + 6.0f));
        } else {
            float bound = std::max(e.hx, e.hy) * 1.45f + 10.0f;
            x0 = std::max(0, (int)floorf(e.x - bound));
            x1 = std::min(kWidth - 1, (int)ceilf(e.x + bound));
            y0 = std::max(0, (int)floorf(e.y - bound));
            y1 = std::min(kHeight - 1, (int)ceilf(e.y + bound));
        }

        const float corner_r = std::min(e.hx, e.hy) * 0.92f;
        const float top_cut_y = -e.hy + e.top_lid * (2.0f * e.hy);
        const float bot_cut_y = e.hy - e.bot_lid * (2.0f * e.hy);
        const float lid_slope = tanf(e.lid_tilt);

        for (int y = y0; y <= y1; ++y) {
            uint16_t *row = fb + y * kWidth;
            for (int x = x0; x <= x1; ++x) {
                float d;
                if (e.use_arc) {
                    d = sd_eye_arc(e.arc, (float)x, (float)y);
                } else {
                    float dx = (float)x - e.x;
                    float dy = (float)y - e.y;
                    // Rotate into eye-local coordinates (inverse head roll)
                    float lx = dx * cos_r + dy * sin_r;
                    float ly = -dx * sin_r + dy * cos_r;
                    d = sd_rounded_box(lx, ly, e.hx, e.hy, corner_r);

                    // Top eyelid cut (tilted for Angry / Drowsy / Recoil)
                    if (e.top_lid > 0.01f && e.wink < 0.7f) {
                        float lid_line = top_cut_y + lx * lid_slope;
                        float d_top = lid_line - ly;
                        if (d_top > d) d = d_top;
                    }
                    // Bottom eyelid cut
                    if (e.bot_lid > 0.01f && e.wink < 0.7f) {
                        float d_bot = ly - bot_cut_y;
                        if (d_bot > d) d = d_bot;
                    }
                }

                if (d > 6.5f) continue;

                uint16_t prev = row[x];
                if (byte_swap_for_spi) prev = (uint16_t)((prev >> 8) | (prev << 8));
                float pr = (float)((prev >> 8) & 0xF8);
                float pg = (float)((prev >> 3) & 0xFC);
                float pb = (float)((prev << 3) & 0xF8);

                if (d <= 0.75f) {
                    // Anti-aliased luminous white eye fill
                    float alpha = clampf(0.75f - d, 0.0f, 1.0f);
                    // Subtle top-to-bottom glossy tint (pure white -> very faint cool tint)
                    float er = 248.0f;
                    float eg = 252.0f;
                    float eb = 255.0f;
                    uint8_t r = (uint8_t)clampf(lerpf(pr, er, alpha), 0.0f, 255.0f);
                    uint8_t g = (uint8_t)clampf(lerpf(pg, eg, alpha), 0.0f, 255.0f);
                    uint8_t b = (uint8_t)clampf(lerpf(pb, eb, alpha), 0.0f, 255.0f);
                    row[x] = pack_rgb565(r, g, b, byte_swap_for_spi);
                } else {
                    // Soft 6px outer rim bloom
                    float glow = (1.0f - (d - 0.75f) / 5.75f);
                    glow = glow * glow * 0.34f;
                    uint8_t r = (uint8_t)clampf(pr + gr * glow, 0.0f, 255.0f);
                    uint8_t g = (uint8_t)clampf(pg + gg * glow, 0.0f, 255.0f);
                    uint8_t b = (uint8_t)clampf(pb + gb * glow, 0.0f, 255.0f);
                    row[x] = pack_rgb565(r, g, b, byte_swap_for_spi);
                }
            }
        }
    }

    // Minimalist corner status dots (top-right): BLE dot (cyan/dim) + Wi-Fi/EspHub dot (green/amber)
    auto draw_dot = [&](int dcx, int dcy, uint8_t r, uint8_t g, uint8_t b) {
        uint16_t col = pack_rgb565(r, g, b, byte_swap_for_spi);
        for (int dy = -3; dy <= 3; ++dy) {
            for (int dx = -3; dx <= 3; ++dx) {
                if (dx * dx + dy * dy <= 9) {
                    int px = dcx + dx, py = dcy + dy;
                    if (px >= 0 && px < kWidth && py >= 0 && py < kHeight) {
                        fb[py * kWidth + px] = col;
                    }
                }
            }
        }
    };
    if (ble_connected) {
        draw_dot(kWidth - 12, 12, 56, 215, 255);
    } else {
        draw_dot(kWidth - 12, 12, 42, 54, 72);
    }
    if (wifi_online) {
        draw_dot(kWidth - 24, 12, 54, 214, 118);
    }
    if (manual_mode_) {
        draw_dot(12, 12, 255, 185, 50);
    }
}

}  // namespace grok
