#include "grok_engine.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>

namespace grok {

namespace {

static constexpr float kPi  = 3.14159265358979323846f;
static constexpr float kTau = 6.28318530717958647692f;
static constexpr float kDeg = kPi / 180.0f;

static inline float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline float lerpf(float a, float b, float t) {
    return a + (b - a) * t;
}

static inline float len2(float x, float y) {
    return sqrtf(x * x + y * y);
}

static inline float smin(float a, float b, float k) {
    float h = std::max(k - fabsf(a - b), 0.0f) / k;
    return std::min(a, b) - h * h * k * 0.25f;
}

static inline float sd_circle(float x, float y, float cx, float cy, float r) {
    return len2(x - cx, y - cy) - r;
}

static inline float sd_segment(float x, float y, float ax, float ay, float bx, float by, float r) {
    float pax = x - ax, pay = y - ay, bax = bx - ax, bay = by - ay;
    float denom = bax * bax + bay * bay;
    float h = denom > 1e-6f ? clampf((pax * bax + pay * bay) / denom, 0.0f, 1.0f) : 0.0f;
    return len2(pax - bax * h, pay - bay * h) - r;
}

static inline float sd_uneven_capsule(float x, float y, float r1, float r2, float h) {
    x = fabsf(x);
    y = -y;
    float b = (r1 - r2) / h;
    float a = sqrtf(std::max(0.0f, 1.0f - b * b));
    float k = -b * x + a * y;
    if (k < 0.0f) return len2(x, y) - r1;
    if (k > a * h) return len2(x, y - h) - r2;
    return a * x + b * y - r1;
}

static inline float sd_poly(float px, float py, const float (*v)[2], int n) {
    float d = (px - v[0][0]) * (px - v[0][0]) + (py - v[0][1]) * (py - v[0][1]);
    float s = 1.0f;
    for (int i = 0, j = n - 1; i < n; j = i, i++) {
        float ex = v[j][0] - v[i][0], ey = v[j][1] - v[i][1];
        float wx = px - v[i][0], wy = py - v[i][1];
        float t = clampf((wx * ex + wy * ey) / (ex * ex + ey * ey), 0.0f, 1.0f);
        float bx = wx - ex * t, by = wy - ey * t;
        float dd = bx * bx + by * by;
        if (dd < d) d = dd;
        bool c1 = py >= v[i][1], c2 = py < v[j][1], c3 = ex * wy > ey * wx;
        if ((c1 && c2 && c3) || (!c1 && !c2 && !c3)) s = -s;
    }
    return s * sqrtf(d);
}

static float sd_ngon(float x, float y, int n, float rot_deg, float rounding, float inner) {
    float pts[16][2];
    int steps = inner > 0.0f ? n * 2 : n;
    for (int i = 0; i < steps; ++i) {
        float a = (rot_deg - 90.0f) * kDeg + (kTau * i) / steps;
        float r = (inner > 0.0f && (i & 1)) ? inner : 1.0f;
        pts[i][0] = cosf(a) * (r - rounding);
        pts[i][1] = sinf(a) * (r - rounding);
    }
    return sd_poly(x, y, pts, steps) - rounding;
}

static float sd_heart(float x, float y) {
    float fx = fabsf(x * 0.95f);
    float fy = 0.42f - y * 0.95f;
    float d;
    if (fy + fx > 1.0f) {
        d = len2(fx - 0.25f, fy - 0.75f) - 1.41421356f * 0.25f;
    } else {
        float m = 0.5f * std::max(fx + fy, 0.0f);
        float d1 = fx * fx + (fy - 1.0f) * (fy - 1.0f);
        float d2 = (fx - m) * (fx - m) + (fy - m) * (fy - m);
        d = sqrtf(std::min(d1, d2)) * (fx >= fy ? 1.0f : -1.0f);
    }
    return d - 0.06f;
}

static inline void rot_pt(float x, float y, float deg, float &ox, float &oy) {
    float c = cosf(-deg * kDeg), s = sinf(-deg * kDeg);
    ox = x * c - y * s;
    oy = x * s + y * c;
}

static float eval_shape_sdf(int id, float x, float y) {
    float rx, ry;
    switch (id) {
        case 0: // Circle
            return sd_circle(x, y, 0.0f, 0.0f, 1.0f);
        case 1: { // Cloud
            float d = sd_circle(x, y, -0.50f, 0.12f, 0.42f);
            d = smin(d, sd_circle(x, y, -0.08f, -0.26f, 0.50f), 0.08f);
            d = smin(d, sd_circle(x, y,  0.44f, -0.10f, 0.45f), 0.08f);
            d = smin(d, sd_circle(x, y,  0.36f,  0.36f, 0.40f), 0.08f);
            d = smin(d, sd_circle(x, y, -0.12f,  0.36f, 0.42f), 0.08f);
            d = smin(d, sd_circle(x, y,  0.00f,  0.00f, 0.50f), 0.08f);
            return d;
        }
        case 2: // Tilted Square
            rot_pt(x, y, 14.0f, rx, ry);
            return sd_ngon(rx, ry, 4, 45.0f, 0.32f, 0.0f);
        case 3: // Sparkle
            return sd_ngon(x, y, 4, 0.0f, 0.22f, 0.52f);
        case 4: { // Clover
            float d = sd_circle(x, y, 0.0f, -0.5f, 0.48f);
            d = smin(d, sd_circle(x, y,  0.5f,  0.0f, 0.48f), 0.18f);
            d = smin(d, sd_circle(x, y,  0.0f,  0.5f, 0.48f), 0.18f);
            d = smin(d, sd_circle(x, y, -0.5f,  0.0f, 0.48f), 0.18f);
            d = smin(d, sd_circle(x, y,  0.0f,  0.0f, 0.50f), 0.18f);
            return d;
        }
        case 5: // Pebble
            rot_pt(x, y, -112.0f, rx, ry);
            return sd_uneven_capsule(rx, ry, 0.66f, 0.36f, 0.50f);
        case 6: { // Flower
            float d = sd_circle(x, y, 0.0f, 0.0f, 0.62f);
            for (int i = 0; i < 8; ++i) {
                float a = i * kTau / 8.0f + 0.2f;
                d = smin(d, sd_circle(x, y, cosf(a) * 0.64f, sinf(a) * 0.64f, 0.33f), 0.05f);
            }
            return d;
        }
        case 7: // Drop
            return smin(sd_circle(x, y, 0.12f, 0.14f, 0.72f), sd_circle(x, y, -0.56f, -0.62f, 0.12f), 0.75f);
        case 8: // Pill
            rot_pt(x, y, -16.0f, rx, ry);
            return sd_segment(rx, ry, -0.48f, 0.0f, 0.48f, 0.0f, 0.50f);
        case 9: // Triangle
            rot_pt(x, y, -8.0f, rx, ry);
            return sd_ngon(rx, ry, 3, 90.0f, 0.30f, 0.0f);
        case 10: // Pentagon
            rot_pt(x, y, -10.0f, rx, ry);
            return sd_ngon(rx, ry, 5, 0.0f, 0.26f, 0.0f);
        case 11: // Burst
            return sd_ngon(x, y, 8, 0.0f, 0.14f, 0.74f);
        case 12: // Hexagon
            rot_pt(x, y, 8.0f, rx, ry);
            return sd_ngon(rx, ry, 6, 0.0f, 0.26f, 0.0f);
        case 13: // Squircle
            return sd_ngon(x, y, 4, 45.0f, 0.42f, 0.0f);
        case 14: // Star
            return sd_ngon(x, y, 5, 0.0f, 0.16f, 0.55f);
        case 15: // Heart
            return sd_heart(x, y);
        default:
            return sd_circle(x, y, 0.0f, 0.0f, 1.0f);
    }
}

template <typename Fn>
static void sample_sdf_ring(Fn f, float *out, bool normalize_ring) {
    for (int i = 0; i < GrokFaceEngine::kRingN; ++i) {
        float a = -kPi * 0.5f + (kTau * i) / GrokFaceEngine::kRingN;
        float dx = cosf(a), dy = sinf(a);
        float t = 0.0f;
        while (t < 3.0f && f(dx * t, dy * t) < 0.0f) t += 0.02f;
        float lo = std::max(0.0f, t - 0.02f), hi = t;
        for (int k = 0; k < 14; ++k) {
            float m = 0.5f * (lo + hi);
            if (f(dx * m, dy * m) < 0.0f) lo = m;
            else hi = m;
        }
        out[i * 2 + 0] = dx * hi;
        out[i * 2 + 1] = dy * hi;
    }
    if (normalize_ring) {
        float x0 = 1e9f, x1 = -1e9f, y0 = 1e9f, y1 = -1e9f;
        for (int i = 0; i < GrokFaceEngine::kRingN; ++i) {
            float x = out[i * 2], y = out[i * 2 + 1];
            x0 = std::min(x0, x); x1 = std::max(x1, x);
            y0 = std::min(y0, y); y1 = std::max(y1, y);
        }
        float cx = 0.5f * (x0 + x1), cy = 0.5f * (y0 + y1);
        float s = 1.0f / std::max(0.5f * (x1 - x0), 0.5f * (y1 - y0));
        for (int i = 0; i < GrokFaceEngine::kRingN; ++i) {
            out[i * 2 + 0] = (out[i * 2 + 0] - cx) * s;
            out[i * 2 + 1] = (out[i * 2 + 1] - cy) * s;
        }
    }
}

struct ThemeSpec {
    const char *name;
    uint8_t bg_r, bg_g, bg_b;
    uint8_t body_r, body_g, body_b;
    uint8_t eye_r, eye_g, eye_b;
    uint8_t rgb_r, rgb_g, rgb_b;
};

static constexpr ThemeSpec kThemes[GrokFaceEngine::kThemeCount] = {
    {"Grok Dark",     0,   0,   0,  250, 250, 252,   12,  12,  16,  235, 240, 255},
    {"Grok Light",  245, 244, 240,   16,  16,  20,  255, 255, 255,  180, 195, 220},
    {"Tangerine",     0,   0,   0,  255, 106,   0,  255, 255, 255,  255, 106,   0},
    {"Violet",        0,   0,   0,  145,  89, 254,  255, 255, 255,  145,  89, 254},
    {"Aurora Blue",   0,   0,   0,   16, 132, 254,  255, 255, 255,   16, 132, 254},
    {"Emerald",       0,   0,   0,    0, 201, 114,  255, 255, 255,    0, 201, 114},
    {"Hot Pink",      0,   0,   0,  255,  47, 154,  255, 255, 255,  255,  47, 154},
    {"Solar Gold",    0,   0,   0,  255, 199,   0,   20,  18,  16,  255, 199,   0},
};

static constexpr uint8_t kTrailColors[6][3] = {
    {255,  77, 109}, // coral pink
    {177,  76, 255}, // electric purple
    { 77, 124, 255}, // sky blue
    { 61, 220, 151}, // mint green
    {255, 176,  32}, // warm amber
    {  0, 194, 255}, // cyan
};

static inline uint16_t pack565(uint8_t r, uint8_t g, uint8_t b, bool swap_be) {
    uint16_t c = (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
    if (swap_be) c = (uint16_t)((c >> 8) | (c << 8));
    return c;
}

static inline void blend565_u8(uint16_t &dst, uint8_t r, uint8_t g, uint8_t b,
                               uint16_t src565, uint32_t a, bool swap_be) {
    if (a == 0) return;
    if (a >= 254) {
        dst = src565;
        return;
    }
    uint16_t p = dst;
    if (swap_be) p = (uint16_t)((p >> 8) | (p << 8));
    uint32_t dr = (p >> 11) & 31u;
    uint32_t dg = (p >> 5) & 63u;
    uint32_t db = p & 31u;
    uint32_t sr = (uint32_t)r >> 3;
    uint32_t sg = (uint32_t)g >> 2;
    uint32_t sb = (uint32_t)b >> 3;
    uint32_t ia = 256u - a;
    uint32_t nr = (sr * a + dr * ia + 128u) >> 8;
    uint32_t ng = (sg * a + dg * ia + 128u) >> 8;
    uint32_t nb = (sb * a + db * ia + 128u) >> 8;
    uint16_t out = (uint16_t)((nr << 11) | (ng << 5) | nb);
    if (swap_be) out = (uint16_t)((out >> 8) | (out << 8));
    dst = out;
}

static inline float sd_rbox(float px, float py, float hx, float hy, float rad) {
    float qx = fabsf(px) - (hx - rad);
    float qy = fabsf(py) - (hy - rad);
    float ox = qx > 0.0f ? qx : 0.0f;
    float oy = qy > 0.0f ? qy : 0.0f;
    float m = qx > qy ? qx : qy;
    return sqrtf(ox * ox + oy * oy) + (m < 0.0f ? m : 0.0f) - rad;
}

}  // namespace

GrokFaceEngine::GrokFaceEngine() {
    build_all_shapes();
    init_trails();

    memcpy(p_, shapes_[0].pts, sizeof(p_));
    memcpy(t_, shapes_[0].pts, sizeof(t_));
    memset(v_, 0, sizeof(v_));

    sp_scale_.init(1.0f, 200.0f, 16.0f);
    sp_sx_.init(1.0f, 300.0f, 12.0f);
    sp_sy_.init(1.0f, 300.0f, 12.0f);
    sp_x_.init(0.0f, 260.0f, 16.0f);
    sp_y_.init(0.0f, 260.0f, 14.0f);
    sp_rot_.init(0.0f, 140.0f, 12.0f);
    sp_look_x_.init(0.32f, 120.0f, 16.0f);
    sp_look_y_.init(-0.28f, 120.0f, 16.0f);

    sp_ew_.init(0.15f, 260.0f, 20.0f);
    sp_eh_.init(0.40f, 300.0f, 20.0f);
    sp_erot_.init(-18.0f, 200.0f, 18.0f);
    sp_edy_.init(0.0f, 200.0f, 18.0f);
    sp_egap_.init(0.36f, 200.0f, 18.0f);
    sp_eye_op_.init(1.0f, 260.0f, 24.0f);
    sp_open_l_.init(1.0f, 900.0f, 40.0f);
    sp_open_r_.init(1.0f, 900.0f, 40.0f);
    sp_eye_ax_.init(shapes_[0].eye_ax, 200.0f, 20.0f);
    sp_eye_ay_.init(shapes_[0].eye_ay, 200.0f, 20.0f);
    sp_eye_scale_.init(shapes_[0].eye_scale, 200.0f, 20.0f);

    sp_dots_.init(0.0f, 220.0f, 22.0f);
    sp_bang_dot_.init(0.0f, 260.0f, 14.0f);
    sp_badge_.init(0.0f, 320.0f, 14.0f);
    sp_trails_.init(0.0f, 60.0f, 14.0f);
    sp_blush_.init(0.0f, 120.0f, 16.0f);
    sp_happy_curve_.init(0.0f, 240.0f, 20.0f);
    sp_emirror_.init(0.0f, 220.0f, 20.0f);
    sp_dizzy_.init(0.0f, 90.0f, 14.0f);
}

GrokFaceEngine::~GrokFaceEngine() = default;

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

void GrokFaceEngine::build_all_shapes() {
    static const struct { const char *name; float ax, ay, sc; } kMeta[kShapeCount] = {
        {"Circle",        0.10f, -0.14f, 1.00f},
        {"Cloud",         0.10f, -0.12f, 0.96f},
        {"Tilted Sq",     0.10f, -0.14f, 0.96f},
        {"Sparkle",       0.00f, -0.02f, 0.76f},
        {"Clover",        0.08f, -0.10f, 0.94f},
        {"Pebble",        0.16f, -0.08f, 0.98f},
        {"Flower",        0.08f, -0.12f, 0.92f},
        {"Drop",          0.16f, -0.02f, 0.98f},
        {"Pill",          0.16f, -0.10f, 0.94f},
        {"Triangle",      0.02f, -0.06f, 0.85f},
        {"Pentagon",      0.10f, -0.12f, 0.96f},
        {"Burst",         0.08f, -0.10f, 0.90f},
        {"Hexagon",       0.10f, -0.12f, 0.96f},
        {"Squircle",      0.10f, -0.14f, 1.00f},
        {"Star",          0.00f,  0.02f, 0.78f},
        {"Heart",         0.04f, -0.06f, 0.90f},
    };
    for (int i = 0; i < kShapeCount; ++i) {
        shapes_[i].name = kMeta[i].name;
        shapes_[i].eye_ax = kMeta[i].ax;
        shapes_[i].eye_ay = kMeta[i].ay;
        shapes_[i].eye_scale = kMeta[i].sc;
        sample_sdf_ring([i](float x, float y) { return eval_shape_sdf(i, x, y); }, shapes_[i].pts, true);
    }
    sample_sdf_ring([](float x, float y) { return sd_segment(x, y, 0.14f, -0.95f, 0.0f, 0.22f, 0.19f); }, bang_pts_, false);
    sample_sdf_ring([](float x, float y) { return sd_circle(x, y, 0.0f, 0.0f, 1.0f); }, dot_pts_, false);
}

void GrokFaceEngine::init_trails() {
    for (int i = 0; i < 6; ++i) {
        float th = rand_range(0.0f, kTau);
        float ph = rand_range(0.38f, 1.22f);
        float nx = sinf(ph) * cosf(th), ny = sinf(ph) * sinf(th), nz = cosf(ph);
        float ux = -ny, uy = nx, uz = 0.0f;
        float ul = len2(ux, uy);
        if (ul < 1e-4f) { ux = 1.0f; uy = 0.0f; }
        else { ux /= ul; uy /= ul; }
        float vx = ny * uz - nz * uy;
        float vy = nz * ux - nx * uz;
        float vz = nx * uy - ny * ux;
        trails_[i] = {
            ux, uy, uz, vx, vy, vz,
            rand_range(1.14f, 1.42f),
            rand_range(0.0f, kTau),
            rand_range(3.2f, 5.2f) * (i % 3 == 0 ? -1.0f : 1.0f),
            rand_range(1.35f, 2.55f),
            rand_range(-0.55f, 0.55f),
            rand_range(0.055f, 0.088f),
            kTrailColors[i][0], kTrailColors[i][1], kTrailColors[i][2],
        };
    }
}

const char *GrokFaceEngine::shape_name() const { return shapes_[base_shape_].name; }
const char *GrokFaceEngine::theme_name() const { return kThemes[theme_].name; }

void GrokFaceEngine::squash(float amount) {
    sp_sx_.kick(amount * 9.0f);
    sp_sy_.kick(-amount * 9.0f);
}

void GrokFaceEngine::morph_to_shape(int idx, bool boing) {
    idx = ((idx % kShapeCount) + kShapeCount) % kShapeCount;
    cur_shape_ = idx;
    memcpy(t_, shapes_[idx].pts, sizeof(t_));
    sp_eye_ax_.set(shapes_[idx].eye_ax);
    sp_eye_ay_.set(shapes_[idx].eye_ay);
    sp_eye_scale_.set(shapes_[idx].eye_scale);
    if (boing) squash(0.20f);
}

void GrokFaceEngine::morph_to_raw(const float *raw_pts, bool boing) {
    memcpy(t_, raw_pts, sizeof(t_));
    if (boing) squash(0.20f);
}

void GrokFaceEngine::set_shape(int idx, bool boing) {
    base_shape_ = ((idx % kShapeCount) + kShapeCount) % kShapeCount;
    if (state_ != grok_ble::EXPR_THINKING && state_ != grok_ble::EXPR_ALERT) {
        morph_to_shape(base_shape_, boing);
    }
}

void GrokFaceEngine::next_shape() {
    set_shape(base_shape_ + 1, true);
    sp_rot_.kick(35.0f);
}

void GrokFaceEngine::set_theme(int idx) {
    theme_ = ((idx % kThemeCount) + kThemeCount) % kThemeCount;
}

void GrokFaceEngine::next_theme() {
    theme_ = (theme_ + 1) % kThemeCount;
    squash(-0.16f);
    sp_scale_.kick(1.8f);
}

void GrokFaceEngine::start_spin(float dir, float turns, float dur) {
    spin_active_ = true;
    spin_start_ = time_s_;
    spin_dur_ = dur * turns;
    spin_dir_ = dir;
    spin_turns_ = turns;
    spin_tilt_rad_ = rand_range(-18.0f, 18.0f) * kDeg;
    spin_from_phi_ = 0.0f;
    sp_y_.kick(-4.5f);
    squash(-0.14f);
}

void GrokFaceEngine::spawn_particle(float x, float y, float vx, float vy, float r, float life, float drag,
                                    uint8_t cr, uint8_t cg, uint8_t cb, bool is_z) {
    for (auto &pt : particles_) {
        if (!pt.active) {
            pt = {true, is_z, x, y, vx, vy, r, 0.0f, life, drag, cr, cg, cb};
            return;
        }
    }
}

void GrokFaceEngine::spawn_burst(int count) {
    for (int i = 0; i < count; ++i) {
        float a = rand_range(0.0f, kTau);
        float spd = rand_range(1.8f, 3.6f);
        const uint8_t *col = kTrailColors[i % 6];
        spawn_particle(cosf(a) * 0.7f, sinf(a) * 0.7f, cosf(a) * spd, sinf(a) * spd,
                       rand_range(0.055f, 0.11f), rand_range(0.55f, 1.05f), 2.5f,
                       col[0], col[1], col[2], false);
    }
}

void GrokFaceEngine::set_eye_pose(int pose_id) {
    // 0=normal, 1=happy, 2=focused, 3=surprised, 4=round, 5=sleepy
    switch (pose_id) {
        case 1: // happy
            sp_ew_.set(0.25f); sp_eh_.set(0.11f); sp_erot_.set(-10.0f); sp_edy_.set(-0.04f); sp_egap_.set(0.42f);
            sp_happy_curve_.set(1.0f); sp_blush_.set(0.75f);
            break;
        case 2: // focused (working)
            sp_ew_.set(0.15f); sp_eh_.set(0.26f); sp_erot_.set(-22.0f); sp_edy_.set(0.0f); sp_egap_.set(0.35f);
            sp_happy_curve_.set(0.0f); sp_blush_.set(0.0f);
            break;
        case 3: // surprised
            sp_ew_.set(0.24f); sp_eh_.set(0.48f); sp_erot_.set(-10.0f); sp_edy_.set(-0.02f); sp_egap_.set(0.42f);
            sp_happy_curve_.set(0.0f); sp_blush_.set(0.15f);
            break;
        case 4: // round (notify)
            sp_ew_.set(0.23f); sp_eh_.set(0.30f); sp_erot_.set(-8.0f); sp_edy_.set(0.01f); sp_egap_.set(0.44f);
            sp_happy_curve_.set(0.0f); sp_blush_.set(0.0f);
            break;
        case 5: // sleepy
            sp_ew_.set(0.24f); sp_eh_.set(0.055f); sp_erot_.set(0.0f); sp_edy_.set(0.10f); sp_egap_.set(0.40f);
            sp_happy_curve_.set(0.0f); sp_blush_.set(0.0f);
            break;
        default: // normal Grok Bot
            sp_ew_.set(0.15f); sp_eh_.set(0.40f); sp_erot_.set(-18.0f); sp_edy_.set(0.0f); sp_egap_.set(0.36f);
            sp_happy_curve_.set(0.0f); sp_blush_.set(0.0f);
            break;
    }
}

void GrokFaceEngine::set_expression(grok_ble::ExpressionId expr) {
    if ((uint8_t)expr >= grok_ble::EXPR_COUNT) return;
    grok_ble::ExpressionId prev = state_;
    state_ = expr;
    idle_s_ = 0.0f;
    mood_ = MOOD_NONE;
    sp_emirror_.set(0.0f);
    sp_dizzy_.set(0.0f);

    sp_open_l_.set(1.0f);
    sp_open_r_.set(1.0f);
    sp_dots_.set(0.0f);
    sp_bang_dot_.set(0.0f);
    sp_trails_.set(0.0f);
    sp_eye_op_.set(1.0f);
    sp_scale_.set(1.0f);
    sp_rot_.set(0.0f);
    sp_x_.set(0.0f);
    sp_y_.set(0.0f);
    if (expr != grok_ble::EXPR_NOTIFY) sp_badge_.set(0.0f);
    set_eye_pose(0);

    if (prev == grok_ble::EXPR_THINKING && expr != grok_ble::EXPR_THINKING) {
        sp_scale_.kick(4.0f);
        squash(0.28f);
    }
    if (prev == grok_ble::EXPR_ALERT && expr != grok_ble::EXPR_ALERT) {
        sp_scale_.x = 0.65f;
    }

    switch (expr) {
        case grok_ble::EXPR_IDLE:
            morph_to_shape(base_shape_, prev != expr);
            sp_look_x_.set(0.32f);
            sp_look_y_.set(-0.28f);
            break;
        case grok_ble::EXPR_HAPPY:
            morph_to_shape(base_shape_, true);
            set_eye_pose(1);
            sp_y_.kick(-5.5f);
            squash(-0.22f);
            spawn_burst(6);
            break;
        case grok_ble::EXPR_WORKING:
            init_trails();
            sp_trails_.set(1.0f);
            set_eye_pose(2);
            work_morph_idx_ = 0;
            next_work_morph_t_ = time_s_ + 1.2f;
            morph_to_shape(base_shape_, true);
            break;
        case grok_ble::EXPR_THINKING:
            morph_to_raw(dot_pts_, false);
            sp_scale_.set(0.22f);
            sp_eye_op_.set(0.0f);
            sp_dots_.set(1.0f);
            break;
        case grok_ble::EXPR_CELEBRATE:
            morph_to_shape(base_shape_, true);
            set_eye_pose(1);
            start_spin(1.0f, 1.0f, 0.95f);
            spawn_burst(12);
            wiggle_t_ = 0.0f;
            break;
        case grok_ble::EXPR_SURPRISED:
            morph_to_shape(base_shape_, true);
            set_eye_pose(3);
            sp_scale_.kick(3.2f);
            squash(-0.24f);
            break;
        case grok_ble::EXPR_ALERT:
            morph_to_raw(bang_pts_, true);
            sp_eye_op_.set(0.0f);
            sp_bang_dot_.set(1.0f);
            sp_scale_.set(0.95f);
            next_alert_kick_t_ = time_s_ + 0.5f;
            break;
        case grok_ble::EXPR_NOTIFY:
            morph_to_shape(base_shape_, true);
            set_eye_pose(4);
            sp_badge_.set(1.0f);
            sp_look_x_.set(0.65f);
            sp_look_y_.set(-0.65f);
            break;
        case grok_ble::EXPR_SLEEPING:
            morph_to_shape(base_shape_, true);
            set_eye_pose(5);
            sp_look_x_.set(0.0f);
            sp_look_y_.set(0.32f);
            next_sleep_z_t_ = time_s_ + 0.6f;
            break;
        default:
            break;
    }
}

void GrokFaceEngine::next_expression() {
    uint8_t n = ((uint8_t)state_ + 1u) % grok_ble::EXPR_COUNT;
    set_expression(static_cast<grok_ble::ExpressionId>(n));
}

void GrokFaceEngine::prev_expression() {
    uint8_t p = ((uint8_t)state_ + grok_ble::EXPR_COUNT - 1u) % grok_ble::EXPR_COUNT;
    set_expression(static_cast<grok_ble::ExpressionId>(p));
}

void GrokFaceEngine::trigger_blink() {
    sp_open_l_.set(0.08f);
    sp_open_r_.set(0.08f);
    blink_reopen_t_ = time_s_ + 0.095f;
}

void GrokFaceEngine::trigger_nod() {
    // L3: Nod + morph to next Grok Bot shape with jelly wobble!
    nod_t_ = 0.0f;
    next_shape();
    sp_y_.kick(-4.5f);
    idle_s_ = 0.0f;
}

void GrokFaceEngine::trigger_bounce_wiggle() {
    // R3: Real Grok Bot 3D head-over-heels tumble spin + starburst + servo wiggle!
    wiggle_t_ = 0.0f;
    start_spin(rand_unit() < 0.7f ? 1.0f : -1.0f, 1.0f, 0.95f);
    spawn_burst(10);
    idle_s_ = 0.0f;
}

void GrokFaceEngine::trigger_center_home() {
    // Center short press: Next color theme + blink + re-center servos!
    servo_yaw_ = 0.0f;
    servo_pitch_ = 18.0f;
    next_theme();
    trigger_blink();
    idle_s_ = 0.0f;
}

const char *GrokFaceEngine::mood_name() const {
    static const char *kNames[MOOD_COUNT] = {"none", "content", "grumpy", "drowsy", "dizzy", "startled"};
    return kNames[mood_ < MOOD_COUNT ? mood_ : 0];
}

void GrokFaceEngine::spawn_heart() {
    // Small hearts drift up and out from the top corners of the head.
    heart_side_ = -heart_side_;
    const float side = heart_side_;
    for (auto &pt : particles_) {
        if (pt.active) continue;
        pt = {};
        pt.active = true;
        pt.is_heart = true;
        pt.x = side * rand_range(0.6f, 0.82f);
        pt.y = rand_range(-0.6f, -0.42f);
        pt.vx = side * rand_range(0.12f, 0.3f);
        pt.vy = rand_range(-0.6f, -0.42f);
        pt.r = rand_range(0.12f, 0.15f);
        pt.life = rand_range(1.4f, 1.8f);
        pt.drag = 0.5f;
        pt.cr = 255; pt.cg = 84; pt.cb = 134;
        return;
    }
}

void GrokFaceEngine::restore_state_pose() {
    static constexpr int kPoseForState[grok_ble::EXPR_COUNT] = {0, 1, 2, 0, 1, 3, 0, 4, 5};
    set_eye_pose(kPoseForState[state_ < grok_ble::EXPR_COUNT ? state_ : 0]);
    const bool eyes_hidden = (state_ == grok_ble::EXPR_THINKING || state_ == grok_ble::EXPR_ALERT);
    sp_eye_op_.set(eyes_hidden ? 0.0f : 1.0f);
    sp_open_l_.set(1.0f);
    sp_open_r_.set(1.0f);
    sp_emirror_.set(0.0f);
    sp_dizzy_.set(0.0f);
}

void GrokFaceEngine::end_mood() {
    if (mood_ == MOOD_NONE) return;
    mood_ = MOOD_NONE;
    restore_state_pose();
}

void GrokFaceEngine::start_mood(Mood m, float duration_s) {
    const bool fresh = (mood_ != m);
    if (fresh && mood_ != MOOD_NONE) restore_state_pose();
    mood_ = m;
    mood_until_ = duration_s > 0.0f ? time_s_ + duration_s : -1.0f;
    if (fresh) mood_t_ = 0.0f;
    idle_s_ = 0.0f;

    switch (m) {
        case MOOD_CONTENT:
            set_eye_pose(1);  // ^^ eyes + blush
            squash(0.12f);
            sp_y_.kick(-2.2f);
            if (time_s_ - last_heart_t_ > 0.3f) {
                last_heart_t_ = time_s_;
                spawn_heart();
                if (rand_unit() < 0.5f) spawn_heart();
            }
            break;
        case MOOD_GRUMPY:
            // Flat slits tilted inward: an annoyed glare.
            sp_ew_.set(0.27f); sp_eh_.set(0.12f); sp_erot_.set(0.0f); sp_edy_.set(0.03f); sp_egap_.set(0.46f);
            sp_happy_curve_.set(0.0f); sp_blush_.set(0.0f);
            sp_emirror_.set(24.0f);
            mood_t_ = 0.0f;  // replay the head shake on every stroke against the grain
            squash(-0.15f);
            break;
        case MOOD_DROWSY:
            break;
        case MOOD_DIZZY:
            sp_emirror_.set(0.0f);
            sp_happy_curve_.set(0.0f);
            sp_rot_.kick((rand_unit() < 0.5f ? -1.0f : 1.0f) * 240.0f);
            squash(0.24f);
            break;
        case MOOD_STARTLED:
            set_eye_pose(3);
            mood_t_ = 0.0f;
            sp_scale_.kick(3.5f);
            squash(-0.3f);
            sp_y_.kick(-6.0f);
            trigger_blink();
            break;
        default:
            break;
    }
}

void GrokFaceEngine::apply_mood(float dt) {
    if (mood_ == MOOD_NONE) return;
    mood_t_ += dt;
    if (mood_until_ >= 0.0f && time_s_ >= mood_until_) {
        end_mood();
        return;
    }
    // Fade the overlay out over its last 0.6 s.
    const float remain = mood_until_ >= 0.0f ? clampf((mood_until_ - time_s_) / 0.6f, 0.0f, 1.0f) : 1.0f;

    switch (mood_) {
        case MOOD_CONTENT:
            sp_happy_curve_.set(1.0f);
            sp_blush_.set(0.95f);
            sp_look_x_.set(0.0f);
            sp_look_y_.set(-0.55f);
            sp_rot_.set(sinf(mood_t_ * 3.4f) * 7.0f * remain);
            break;
        case MOOD_GRUMPY: {
            sp_happy_curve_.set(0.0f);
            sp_blush_.set(0.0f);
            const float no_no = clampf(1.0f - mood_t_ / 0.75f, 0.0f, 1.0f);
            sp_x_.set(sinf(mood_t_ * 24.0f) * 1.8f * no_no);
            sp_rot_.set(sinf(mood_t_ * 24.0f) * 9.0f * no_no);
            sp_look_x_.set(0.0f);
            sp_look_y_.set(0.05f);
            break;
        }
        case MOOD_DROWSY: {
            const float p = clampf(drowsy_p_, 0.0f, 1.0f);
            // Lids sink and each slow blink stays shut a little longer.
            const float cyc = fmodf(mood_t_, 1.7f) / 1.7f;
            const float shut_frac = lerpf(0.12f, 0.6f, p);
            const float blink = cyc > 1.0f - shut_frac ? sinf((cyc - (1.0f - shut_frac)) / shut_frac * kPi) : 0.0f;
            const float sink = sqrtf(p);
            const float open = lerpf(1.0f, 0.22f, sink) * (1.0f - 0.85f * blink);
            sp_open_l_.set(open);
            sp_open_r_.set(open);
            sp_edy_.set(0.09f * p);
            sp_erot_.set(lerpf(-18.0f, 0.0f, std::min(1.0f, p * 2.0f)));
            sp_ew_.set(lerpf(0.15f, 0.27f, sink));
            sp_look_x_.set(0.0f);
            sp_look_y_.set(lerpf(-0.6f, 0.3f, p));
            sp_y_.set(0.9f * p);
            sp_rot_.set(sinf(mood_t_ * 1.3f) * 4.0f * p);
            sp_happy_curve_.set(0.0f);
            sp_blush_.set(0.3f * p);
            break;
        }
        case MOOD_DIZZY:
            sp_dizzy_.set(remain);
            sp_eye_op_.set(1.0f - remain);
            sp_rot_.set(sinf(mood_t_ * 6.5f) * 13.0f * remain);
            sp_x_.set(sinf(mood_t_ * 4.3f) * 1.5f * remain);
            sp_y_.set(cosf(mood_t_ * 4.3f) * 0.5f * remain);
            sp_happy_curve_.set(0.0f);
            sp_blush_.set(0.0f);
            break;
        case MOOD_STARTLED: {
            const float tremble = clampf(1.0f - mood_t_ / 0.6f, 0.0f, 1.0f);
            sp_x_.set(sinf(mood_t_ * 45.0f) * 0.35f * tremble);
            sp_look_x_.set(0.0f);
            sp_look_y_.set(0.8f);  // looking down: "I'm off the ground!"
            sp_happy_curve_.set(0.0f);
            sp_blush_.set(0.15f);
            break;
        }
        default:
            break;
    }
}

void GrokFaceEngine::update(const ControlInput &in, float dt) {
    dt = clampf(dt, 0.001f, 0.05f);
    time_s_ += dt;

    bool stick_active = (fabsf(in.pan_x) > 0.06f) || (fabsf(in.tilt_y) > 0.06f) ||
                        (fabsf(in.gaze_x) > 0.06f) || (fabsf(in.gaze_y) > 0.06f) ||
                        in.wink_left || in.wink_right || in.head_touched || in.screen_touched;
    if (stick_active) idle_s_ = 0.0f;
    else idle_s_ += dt;

    const bool eyes_hidden = (state_ == grok_ble::EXPR_THINKING || state_ == grok_ble::EXPR_ALERT);

    // A hand lands on the head -> glance up at it
    if (in.head_touched && !prev_head_touch_ && !eyes_hidden && mood_ != MOOD_DIZZY &&
        state_ != grok_ble::EXPR_SLEEPING) {
        sp_look_x_.set(0.0f);
        sp_look_y_.set(-0.9f);
        sp_y_.kick(-2.0f);
    }
    prev_head_touch_ = in.head_touched;

    // Quick pat -> joyful bounce + starburst + happy blush (and wake up)
    if (in.head_tap) {
        if (state_ == grok_ble::EXPR_SLEEPING) {
            set_expression(grok_ble::EXPR_IDLE);
            trigger_blink();
        }
        sp_y_.kick(-5.0f);
        squash(-0.22f);
        spawn_burst(6);
        if (mood_ != MOOD_DIZZY) {
            end_mood();
            pet_timer_ = 1.4f;
        }
    } else if (pet_timer_ > 0.0f) {
        pet_timer_ = std::max(0.0f, pet_timer_ - dt);
    }

    // Strokes: with the grain -> content purr with hearts; against it -> grumpy glare
    if (in.head_stroke != 0) {
        if (eyes_hidden) {
            sp_y_.kick(-3.0f);
            squash(-0.12f);
        } else if (mood_ != MOOD_DIZZY) {
            if (state_ == grok_ble::EXPR_SLEEPING) {
                set_expression(grok_ble::EXPR_IDLE);
                trigger_blink();
            }
            pet_timer_ = 0.0f;
            if (in.head_stroke > 0) start_mood(MOOD_CONTENT, 2.8f);
            else start_mood(MOOD_GRUMPY, 2.4f);
        }
    }

    // A resting hand -> eyelids droop until it dozes off
    constexpr float kDrowsyStartS = 1.2f;
    constexpr float kDrowsyFallS = 3.3f;
    if (in.head_hold_s > kDrowsyStartS && !eyes_hidden && state_ != grok_ble::EXPR_SLEEPING &&
        (mood_ == MOOD_NONE || mood_ == MOOD_DROWSY || mood_ == MOOD_CONTENT)) {
        if (mood_ != MOOD_DROWSY) start_mood(MOOD_DROWSY, -1.0f);
        drowsy_p_ = clampf((in.head_hold_s - kDrowsyStartS) / kDrowsyFallS, 0.0f, 1.0f);
        if (drowsy_p_ >= 1.0f) {
            set_expression(grok_ble::EXPR_SLEEPING);
        }
    } else if (mood_ == MOOD_DROWSY && in.head_hold_s <= 0.0f) {
        end_mood();
        trigger_blink();
        sp_y_.kick(-2.5f);
    }

    // Shaken -> dizzy spiral eyes
    if (in.shaken) {
        if (eyes_hidden || state_ == grok_ble::EXPR_SLEEPING) set_expression(grok_ble::EXPR_IDLE);
        start_mood(MOOD_DIZZY, 3.0f);
    }

    // Picked up -> startled, looking down; put down -> relieved blink
    if (in.picked_up && mood_ != MOOD_DIZZY) {
        if (eyes_hidden) {
            sp_scale_.kick(3.0f);
            squash(-0.25f);
        } else {
            if (state_ == grok_ble::EXPR_SLEEPING) set_expression(grok_ble::EXPR_IDLE);
            start_mood(MOOD_STARTLED, 1.9f);
        }
    }
    if (in.put_down && mood_ != MOOD_DIZZY && !eyes_hidden && state_ != grok_ble::EXPR_SLEEPING) {
        if (mood_ == MOOD_STARTLED) end_mood();
        trigger_blink();
        sp_y_.kick(-3.0f);
        squash(0.14f);
    }

    // Quick screen tap -> bounce + look at finger + wake up if sleeping!
    if (in.screen_touched && !prev_screen_touch_) {
        if (state_ == grok_ble::EXPR_SLEEPING) {
            set_expression(grok_ble::EXPR_IDLE);
        }
        sp_y_.kick(-4.2f);
        squash(-0.18f);
        trigger_blink();
        spawn_burst(5);
    }
    prev_screen_touch_ = in.screen_touched;

    // Physical servo integration from Left Stick
    if (fabsf(in.pan_x) > 0.06f) {
        servo_yaw_ = clampf(servo_yaw_ - in.pan_x * 95.0f * dt, -72.0f, 72.0f);
    }
    if (fabsf(in.tilt_y) > 0.06f) {
        servo_pitch_ = clampf(servo_pitch_ - in.tilt_y * 75.0f * dt, 4.0f, 64.0f);
    }

    // Gaze control from sticks / touchscreen / autonomous Grok Bot behavior
    if (fabsf(in.gaze_x) > 0.06f || fabsf(in.gaze_y) > 0.06f) {
        sp_look_x_.set(clampf(in.gaze_x * 1.05f, -1.0f, 1.0f));
        sp_look_y_.set(clampf(-in.gaze_y * 1.05f, -1.0f, 1.0f));
        sp_x_.set(in.gaze_x * 2.2f);
        sp_y_.set(-in.gaze_y * 1.6f);
        sp_rot_.set(in.gaze_x * 12.0f);
    } else if (fabsf(in.pan_x) > 0.06f || fabsf(in.tilt_y) > 0.06f) {
        sp_look_x_.set(clampf(in.pan_x * 0.85f, -1.0f, 1.0f));
        sp_look_y_.set(clampf(in.tilt_y * 0.70f, -1.0f, 1.0f));
        sp_x_.set(in.pan_x * 1.2f);
        sp_y_.set(in.tilt_y * 0.9f);
        sp_rot_.set(in.pan_x * 7.0f);
    } else if (in.screen_touched && in.screen_touch_x >= 0) {
        float lx = clampf(((float)in.screen_touch_x - 160.0f) / 110.0f, -1.0f, 1.0f);
        float ly = clampf(((float)in.screen_touch_y - 120.0f) / 90.0f, -1.0f, 1.0f);
        sp_look_x_.set(lx);
        sp_look_y_.set(ly);
        sp_x_.set(lx * 1.2f);
        sp_y_.set(ly * 0.9f);
    } else {
        sp_x_.set(0.0f);
        sp_y_.set(0.0f);
        sp_rot_.set(0.0f);
    }

    // Protective single-eye winks (L / R hold)
    if (in.wink_left) {
        sp_open_l_.set(0.08f);
        sp_open_r_.set(1.0f);
        sp_rot_.set(-12.0f);
    } else if (in.wink_right) {
        sp_open_r_.set(0.08f);
        sp_open_l_.set(1.0f);
        sp_rot_.set(12.0f);
    } else {
        // Blink reopen timer
        if (blink_reopen_t_ > 0.0f && time_s_ >= blink_reopen_t_) {
            blink_reopen_t_ = -1.0f;
            sp_open_l_.set(1.0f);
            sp_open_r_.set(1.0f);
            if (double_blink_) {
                double_blink_ = false;
                next_blink_t_ = time_s_ + 0.16f;
            }
        }
        // Autonomous natural blinks
        if (state_ != grok_ble::EXPR_THINKING && state_ != grok_ble::EXPR_ALERT && state_ != grok_ble::EXPR_SLEEPING) {
            if (time_s_ >= next_blink_t_ && blink_reopen_t_ < 0.0f) {
                trigger_blink();
                if (rand_unit() < 0.22f) {
                    double_blink_ = true;
                }
                next_blink_t_ = time_s_ + rand_range(2.0f, 4.8f);
            }
        }
    }

    // State-specific choreography
    if (state_ == grok_ble::EXPR_WORKING && time_s_ >= next_work_morph_t_) {
        static constexpr int kWorkCycle[8] = {12, 9, 0, 10, 7, 13, 8, 1};
        int next = kWorkCycle[work_morph_idx_++ % 8];
        morph_to_shape(next == cur_shape_ ? 0 : next, true);
        if (work_morph_idx_ % 2 == 1) start_spin(rand_unit() < 0.7f ? 1.0f : -1.0f, 1.0f, 1.05f);
        else sp_rot_.kick(rand_range(-90.0f, 90.0f));
        next_work_morph_t_ = time_s_ + 1.65f;
    }
    if (state_ == grok_ble::EXPR_ALERT && time_s_ >= next_alert_kick_t_) {
        sp_rot_.kick((rand_unit() < 0.5f ? -1.0f : 1.0f) * rand_range(55.0f, 95.0f));
        sp_y_.kick(-3.0f);
        next_alert_kick_t_ = time_s_ + 1.45f;
    }
    if (state_ == grok_ble::EXPR_SLEEPING && time_s_ >= next_sleep_z_t_) {
        const ThemeSpec &th = kThemes[theme_];
        spawn_particle(0.55f, -0.58f, rand_range(0.15f, 0.32f), -0.48f, 0.14f, 2.2f, 0.0f,
                       th.body_r, th.body_g, th.body_b, true);
        next_sleep_z_t_ = time_s_ + 1.25f;
    }

    // Autonomous organic glances & playful tricks in Auto mode
    if (!manual_mode_ && !stick_active && mood_ == MOOD_NONE && state_ != grok_ble::EXPR_THINKING &&
        state_ != grok_ble::EXPR_ALERT && state_ != grok_ble::EXPR_SLEEPING) {
        if (time_s_ >= next_look_t_) {
            if (state_ == grok_ble::EXPR_WORKING) {
                sp_look_x_.set(rand_range(-0.85f, 0.85f));
                sp_look_y_.set(rand_range(-0.75f, 0.55f));
                next_look_t_ = time_s_ + rand_range(0.45f, 1.0f);
            } else {
                static constexpr float kSpots[7][2] = {
                    {0.35f, -0.32f}, {0.35f, -0.32f}, {0.62f, -0.45f},
                    {-0.52f, -0.28f}, {-0.22f, 0.28f}, {0.08f, 0.04f}, {0.68f, 0.10f},
                };
                int idx = (int)(rand_unit() * 7.0f) % 7;
                sp_look_x_.set(kSpots[idx][0] + rand_range(-0.08f, 0.08f));
                sp_look_y_.set(kSpots[idx][1] + rand_range(-0.08f, 0.08f));
                next_look_t_ = time_s_ + rand_range(1.6f, 3.8f);
            }
        }
        if (state_ == grok_ble::EXPR_IDLE && time_s_ >= next_trick_t_) {
            float r = rand_unit();
            if (r < 0.35f) {
                sp_y_.kick(-4.2f);
                squash(-0.18f);
            } else if (r < 0.65f) {
                start_spin(1.0f, 1.0f, 1.0f);
            } else {
                // Playful spit particle in gaze direction!
                float gx = sp_look_x_.x, gy = sp_look_y_.x;
                float gl = len2(gx, gy);
                if (gl < 0.1f) { gx = 0.7f; gy = -0.5f; gl = len2(gx, gy); }
                gx /= gl; gy /= gl;
                squash(0.16f);
                sp_x_.kick(-gx * 2.0f);
                sp_y_.kick(-gy * 2.0f);
                const ThemeSpec &th = kThemes[theme_];
                spawn_particle(gx * 0.85f, gy * 0.85f, gx * 3.6f, gy * 3.6f, 0.12f, 1.1f, 3.8f,
                               th.body_r, th.body_g, th.body_b, false);
            }
            next_trick_t_ = time_s_ + rand_range(7.0f, 15.0f);
        }
    }

    // Petting temporary happy boost
    if (mood_ != MOOD_NONE) {
        apply_mood(dt);
    } else if (pet_timer_ > 0.0f) {
        sp_happy_curve_.set(1.0f);
        sp_blush_.set(0.85f);
    } else if (state_ != grok_ble::EXPR_HAPPY && state_ != grok_ble::EXPR_CELEBRATE) {
        sp_happy_curve_.set(0.0f);
        sp_blush_.set(state_ == grok_ble::EXPR_SURPRISED ? 0.15f : 0.0f);
    }

    // Fixed 120 Hz spring sub-steps (silky Grok Bot jelly wobble!)
    int steps = std::max(1, (int)ceilf(dt * 120.0f));
    float h = dt / (float)steps;
    constexpr float kMorphK = 210.0f;
    constexpr float kMorphD = 15.0f;
    for (int s = 0; s < steps; ++s) {
        sp_scale_.step(h); sp_sx_.step(h); sp_sy_.step(h);
        sp_x_.step(h); sp_y_.step(h); sp_rot_.step(h);
        sp_look_x_.step(h); sp_look_y_.step(h);
        sp_ew_.step(h); sp_eh_.step(h); sp_erot_.step(h); sp_edy_.step(h); sp_egap_.step(h);
        sp_eye_op_.step(h); sp_open_l_.step(h); sp_open_r_.step(h);
        sp_eye_ax_.step(h); sp_eye_ay_.step(h); sp_eye_scale_.step(h);
        sp_dots_.step(h); sp_bang_dot_.step(h); sp_badge_.step(h); sp_trails_.step(h);
        sp_blush_.step(h); sp_happy_curve_.step(h);
        sp_emirror_.step(h); sp_dizzy_.step(h);

        for (int i = 0; i < kRingN * 2; ++i) {
            v_[i] += (-kMorphK * (p_[i] - t_[i]) - kMorphD * v_[i]) * h;
            p_[i] += v_[i] * h;
        }
    }

    // Advance orbital trails
    if (sp_trails_.x > 0.01f) {
        for (auto &tr : trails_) {
            tr.phase += tr.speed * dt;
        }
    }

    // Update particles
    for (auto &pt : particles_) {
        if (!pt.active) continue;
        pt.age += dt;
        if (pt.age >= pt.life) {
            pt.active = false;
            continue;
        }
        float damp = expf(-pt.drag * dt);
        pt.vx *= damp;
        pt.vy *= damp;
        pt.x += pt.vx * dt;
        pt.y += pt.vy * dt;
    }

    // Check spin completion
    if (spin_active_ && (time_s_ - spin_start_) >= spin_dur_) {
        spin_active_ = false;
    }

    // Servo action clips (Nod & Wiggle)
    float sv_yaw_add = 0.0f;
    float sv_pitch_add = 0.0f;
    if (nod_t_ >= 0.0f) {
        nod_t_ += dt;
        if (nod_t_ < 0.65f) {
            float s = sinf((nod_t_ / 0.65f) * 2.0f * kTau);
            float env = sinf((nod_t_ / 0.65f) * kPi);
            sv_pitch_add = -s * env * 13.0f;
        } else {
            nod_t_ = -1.0f;
        }
    }
    if (wiggle_t_ >= 0.0f) {
        wiggle_t_ += dt;
        if (wiggle_t_ < 0.95f) {
            float u = wiggle_t_ / 0.95f;
            float env = sinf(u * kPi);
            sv_yaw_add = sinf(u * 3.0f * kTau) * env * 20.0f;
            sv_pitch_add += fabsf(sinf(u * 2.0f * kTau)) * env * 9.0f;
        } else {
            wiggle_t_ = -1.0f;
        }
    }

    // The neck holds still unless the joystick moves it: autonomous gaze only moves the eyes.
    servo_cmd_.yaw_deg = clampf(servo_yaw_ + sv_yaw_add, -75.0f, 75.0f);
    servo_cmd_.pitch_deg = clampf(servo_pitch_ + sv_pitch_add, 4.0f, 66.0f);
}

RgbColor GrokFaceEngine::ambient_rgb() const {
    const ThemeSpec &th = kThemes[theme_];
    float pulse = 0.72f + 0.28f * sinf(time_s_ * 2.4f);
    if (state_ == grok_ble::EXPR_ALERT) {
        float flash = 0.4f + 0.6f * fabsf(sinf(time_s_ * 6.0f));
        return {(uint8_t)(255 * flash), (uint8_t)(38 * flash), (uint8_t)(60 * flash)};
    }
    switch (mood_) {
        case MOOD_CONTENT:
            return {(uint8_t)(255 * pulse), (uint8_t)(90 * pulse), (uint8_t)(150 * pulse)};
        case MOOD_GRUMPY: {
            float f = 0.55f + 0.45f * fabsf(sinf(time_s_ * 4.0f));
            return {(uint8_t)(255 * f), (uint8_t)(40 * f), (uint8_t)(20 * f)};
        }
        case MOOD_DIZZY: {
            float h = time_s_ * 2.5f;
            return {(uint8_t)(127 + 127 * sinf(h)), (uint8_t)(127 + 127 * sinf(h + 2.094f)),
                    (uint8_t)(127 + 127 * sinf(h + 4.189f))};
        }
        case MOOD_STARTLED: {
            float f = clampf(1.0f - mood_t_ / 1.2f, 0.25f, 1.0f);
            return {(uint8_t)(255 * f), (uint8_t)(255 * f), (uint8_t)(255 * f)};
        }
        case MOOD_DROWSY: {
            float f = 1.0f - 0.8f * clampf(drowsy_p_, 0.0f, 1.0f);
            return {(uint8_t)(th.rgb_r * pulse * f), (uint8_t)(th.rgb_g * pulse * f), (uint8_t)(th.rgb_b * pulse * f)};
        }
        default:
            break;
    }
    return {
        (uint8_t)clampf(th.rgb_r * pulse, 0.0f, 255.0f),
        (uint8_t)clampf(th.rgb_g * pulse, 0.0f, 255.0f),
        (uint8_t)clampf(th.rgb_b * pulse, 0.0f, 255.0f),
    };
}

Rect GrokFaceEngine::prepare_frame(bool byte_swap_for_spi, bool ble_connected, bool wifi_online) {
    const ThemeSpec &th = kThemes[theme_];
    FramePlan &pl = plan_;
    pl.swap_be = byte_swap_for_spi;
    pl.bg_r = th.bg_r; pl.bg_g = th.bg_g; pl.bg_b = th.bg_b;
    pl.body_r = (state_ == grok_ble::EXPR_ALERT) ? 255 : th.body_r;
    pl.body_g = (state_ == grok_ble::EXPR_ALERT) ? 38  : th.body_g;
    pl.body_b = (state_ == grok_ble::EXPR_ALERT) ? 60  : th.body_b;
    pl.eye_r = th.eye_r; pl.eye_g = th.eye_g; pl.eye_b = th.eye_b;

    pl.bg565   = pack565(pl.bg_r, pl.bg_g, pl.bg_b, byte_swap_for_spi);
    pl.body565 = pack565(pl.body_r, pl.body_g, pl.body_b, byte_swap_for_spi);
    pl.eye565  = pack565(pl.eye_r, pl.eye_g, pl.eye_b, byte_swap_for_spi);
    pl.edge_count = 0;
    pl.circle_count = 0;
    pl.capsule_count = 0;
    pl.blush[0].active = pl.blush[1].active = false;
    pl.eyes[0].active  = pl.eyes[1].active  = false;
    pl.ble_connected = ble_connected;
    pl.wifi_online = wifi_online;

    int cur_x0 = kWidth, cur_y0 = kHeight, cur_x1 = 0, cur_y1 = 0;
    auto expand_bbox = [&](int x0, int y0, int x1, int y1) {
        if (x0 < cur_x0) cur_x0 = x0;
        if (y0 < cur_y0) cur_y0 = y0;
        if (x1 > cur_x1) cur_x1 = x1;
        if (y1 > cur_y1) cur_y1 = y1;
    };

    auto push_circle = [&](float cx, float cy, float rad, uint8_t r, uint8_t g, uint8_t b, float opacity) {
        if (rad <= 0.25f || opacity <= 0.01f || pl.circle_count >= 40) return;
        int x0 = std::max(0, (int)floorf(cx - rad - 1.5f));
        int x1 = std::min(kWidth - 1, (int)ceilf(cx + rad + 1.5f));
        int y0 = std::max(0, (int)floorf(cy - rad - 1.5f));
        int y1 = std::min(kHeight - 1, (int)ceilf(cy + rad + 1.5f));
        if (x0 > x1 || y0 > y1) return;
        CircleDraw &c = pl.circles[pl.circle_count++];
        c.cx = cx; c.cy = cy; c.r = rad;
        c.r8 = r; c.g8 = g; c.b8 = b;
        c.alpha = (uint8_t)clampf(opacity * 255.0f + 0.5f, 0.0f, 255.0f);
        c.col565 = pack565(r, g, b, byte_swap_for_spi);
        c.x0 = x0; c.y0 = y0; c.x1 = x1; c.y1 = y1;
        expand_bbox(x0, y0, x1 + 1, y1 + 1);
    };

    auto push_capsule = [&](float ax, float ay, float bx, float by, float rad,
                            uint8_t r, uint8_t g, uint8_t b, float opacity, bool front) {
        if (rad <= 0.2f || opacity <= 0.01f || pl.capsule_count >= 176) return;
        int x0 = std::max(0, (int)floorf(std::min(ax, bx) - rad - 1.5f));
        int x1 = std::min(kWidth - 1, (int)ceilf(std::max(ax, bx) + rad + 1.5f));
        int y0 = std::max(0, (int)floorf(std::min(ay, by) - rad - 1.5f));
        int y1 = std::min(kHeight - 1, (int)ceilf(std::max(ay, by) + rad + 1.5f));
        if (x0 > x1 || y0 > y1) return;
        CapsuleDraw &cp = pl.capsules[pl.capsule_count++];
        cp.ax = ax; cp.ay = ay; cp.bx = bx; cp.by = by; cp.r = rad;
        cp.bax = bx - ax; cp.bay = by - ay;
        float d2 = cp.bax * cp.bax + cp.bay * cp.bay;
        cp.inv_len2 = d2 > 1e-6f ? (1.0f / d2) : 0.0f;
        cp.r8 = r; cp.g8 = g; cp.b8 = b;
        cp.alpha = (uint8_t)clampf(opacity * 255.0f + 0.5f, 0.0f, 255.0f);
        cp.col565 = pack565(r, g, b, byte_swap_for_spi);
        cp.front = front;
        cp.x0 = x0; cp.y0 = y0; cp.x1 = x1; cp.y1 = y1;
        expand_bbox(x0, y0, x1 + 1, y1 + 1);
    };

    // Unit-space to screen-space scale (radius 1.0 -> 84 px on 320x240)
    constexpr float kUnitPx = 84.0f;
    const float scr_cx = kWidth * 0.5f;
    const float scr_cy = kHeight * 0.5f;

    float breathe = (state_ == grok_ble::EXPR_SLEEPING)
                        ? (1.0f + sinf(time_s_ * 1.6f) * 0.032f)
                        : (1.0f + sinf(time_s_ * 2.2f) * 0.015f);
    float sc = std::max(0.05f, sp_scale_.x) * breathe;
    if (state_ == grok_ble::EXPR_THINKING) {
        sc *= 1.0f + 0.25f * sinf(time_s_ * 7.5f - 2.1f);
    }

    bool has_tumble = false;
    float tb_phi = 0.0f, tb_a = 0.0f;
    if (spin_active_) {
        float p = clampf((time_s_ - spin_start_) / spin_dur_, 0.0f, 1.0f);
        if (p < 1.0f) {
            has_tumble = true;
            constexpr float K = 0.35f;
            float io = p < K ? (p * p) / K : 1.0f - ((1.0f - p) * (1.0f - p)) / (1.0f - K);
            float e = io + 0.055f * sinf(kPi * clampf((p - 0.5f) / 0.5f, 0.0f, 1.0f));
            tb_phi = spin_from_phi_ * (1.0f - p) + kTau * spin_turns_ * spin_dir_ * e;
            tb_a = spin_tilt_rad_;
            sc *= 1.0f + 0.08f * sinf(kPi * p);
        }
    }

    const float tx = sp_x_.x * 0.06f;
    const float ty = sp_y_.x * 0.08f + (1.0f - sp_sy_.x) * 0.45f * sc;
    const float sx = sc * clampf(sp_sx_.x, 0.55f, 1.55f);
    const float sy = sc * clampf(sp_sy_.x, 0.55f, 1.55f);

    const float base_rot = sp_rot_.x * kDeg + (has_tumble ? (spin_dir_ * 16.0f * sinf(tb_phi) * kDeg) : 0.0f);
    const float cos_b = cosf(base_rot), sin_b = sinf(base_rot);
    const float tb_sq = has_tumble ? (1.0f - 0.16f * fabsf(sinf(tb_phi))) : 1.0f;
    const float ca = cosf(tb_a), sa = sinf(tb_a);

    auto body_to_screen = [&](float ux, float uy, float &ox, float &oy) {
        float x = ux * sx;
        float y = uy * sy;
        if (has_tumble) {
            float u = x * ca + y * sa;
            float v = -x * sa + y * ca;
            v *= tb_sq;
            x = u * ca - v * sa;
            y = u * sa + v * ca;
        }
        float rx = x * cos_b - y * sin_b + tx;
        float ry = x * sin_b + y * cos_b + ty;
        ox = scr_cx + rx * kUnitPx;
        oy = scr_cy + ry * kUnitPx;
    };

    // 1. Precompute 72-vertex polygon + edge slopes ONCE per frame (zero divisions per scanline!)
    float vx[kRingN], vy[kRingN];
    float min_x = 1e9f, max_x = -1e9f, min_y = 1e9f, max_y = -1e9f;
    for (int i = 0; i < kRingN; ++i) {
        body_to_screen(p_[i * 2], p_[i * 2 + 1], vx[i], vy[i]);
        if (vx[i] < min_x) min_x = vx[i];
        if (vx[i] > max_x) max_x = vx[i];
        if (vy[i] < min_y) min_y = vy[i];
        if (vy[i] > max_y) max_y = vy[i];
    }
    for (int i = 0, j = kRingN - 1; i < kRingN; j = i, i++) {
        float ax = vx[j], ay = vy[j], bx = vx[i], by = vy[i];
        if (fabsf(by - ay) < 1e-4f) continue;
        if (ay > by) { std::swap(ax, bx); std::swap(ay, by); }
        PolyEdge &e = pl.edges[pl.edge_count++];
        e.y0 = ay;
        e.y1 = by;
        e.x0 = ax;
        e.dx_dy = (bx - ax) / (by - ay);
    }
    pl.body_x0 = std::max(0, (int)floorf(min_x) - 1);
    pl.body_x1 = std::min(kWidth - 1, (int)ceilf(max_x) + 1);
    pl.body_y0 = std::max(0, (int)floorf(min_y));
    pl.body_y1 = std::min(kHeight - 1, (int)ceilf(max_y));
    expand_bbox(pl.body_x0, pl.body_y0, pl.body_x1 + 1, pl.body_y1 + 1);

    // 2. Precompute 3D orbital trails (12 segments per arc -> smooth & fast)
    float tr = clampf(sp_trails_.x, 0.0f, 1.0f);
    if (tr > 0.02f) {
        for (const auto &o : trails_) {
            float seg = o.arc * tr;
            constexpr int M = 12;
            float pa = o.prec * time_s_;
            float cp = cosf(pa), sp = sinf(pa);
            float prev_sx = 0, prev_sy = 0;
            bool prev_valid = false;
            bool prev_front = false;
            float rad_px = o.width * tr * kUnitPx * 0.5f;
            for (int i = 0; i <= M; ++i) {
                float a = o.phase - seg + (seg * i) / M;
                float c = cosf(a), s = sinf(a);
                float X = (o.ux * c + o.vx * s) * o.radius;
                float Y = (o.uy * c + o.vy * s) * o.radius;
                float Z = (o.uz * c + o.vz * s) * o.radius;
                float X2 = X * cp + Z * sp;
                float Z2 = -X * sp + Z * cp;
                bool is_front = (Z2 > 0.0f);
                float px = scr_cx + X2 * sc * kUnitPx;
                float py = scr_cy + (Y * sc + ty) * kUnitPx;
                if (prev_valid && prev_front == is_front) {
                    float fade = (float)i / (float)M;
                    push_capsule(prev_sx, prev_sy, px, py,
                                 rad_px * (0.45f + 0.55f * fade),
                                 o.r, o.g, o.b, fade * tr, is_front);
                }
                prev_sx = px; prev_sy = py;
                prev_valid = true;
                prev_front = is_front;
            }
        }
    }

    // 3. Precompute cheek blush
    float blush = clampf(sp_blush_.x, 0.0f, 1.0f);
    float eye_op = clampf(sp_eye_op_.x, 0.0f, 1.0f);
    if (blush > 0.04f && eye_op > 0.1f && !has_tumble) {
        float es = sp_eye_scale_.x;
        float lx = clampf(sp_look_x_.x, -1.1f, 1.1f), ly = clampf(sp_look_y_.x, -1.1f, 1.1f);
        float ecx = sp_eye_ax_.x + lx * 0.34f * es;
        float ecy = sp_eye_ay_.x + ly * 0.34f * es + sp_edy_.x;
        for (int idx = 0; idx < 2; ++idx) {
            float side = (idx == 0) ? -1.0f : 1.0f;
            float bsx, bsy;
            body_to_screen(ecx + side * 0.36f * es, ecy + 0.22f * es, bsx, bsy);
            float brx = std::max(2.0f, 16.0f * sx), bry = std::max(2.0f, 9.0f * sy);
            BlushPlan &bp = pl.blush[idx];
            bp.active = true;
            bp.cx = bsx; bp.cy = bsy;
            bp.inv_rx = 1.0f / brx; bp.inv_ry = 1.0f / bry;
            bp.alpha = blush * 0.42f;
            bp.x0 = std::max(0, (int)floorf(bsx - brx));
            bp.x1 = std::min(kWidth - 1, (int)ceilf(bsx + brx));
            bp.y0 = std::max(0, (int)floorf(bsy - bry));
            bp.y1 = std::min(kHeight - 1, (int)ceilf(bsy + bry));
        }
    }

    // 4. Precompute both eyes
    if (eye_op > 0.02f) {
        float es = sp_eye_scale_.x;
        float lx = clampf(sp_look_x_.x, -1.15f, 1.15f);
        float ly = clampf(sp_look_y_.x, -1.15f, 1.15f);
        float ecx = sp_eye_ax_.x + lx * 0.34f * es;
        float ecy = sp_eye_ay_.x + ly * 0.34f * es + sp_edy_.x;
        float gap = sp_egap_.x * es;
        float happy_c = clampf(sp_happy_curve_.x, 0.0f, 1.0f);

        auto setup_eye = [&](int idx, float side, float open) {
            float ex = ecx + side * gap * 0.5f;
            float ey = ecy;
            float fore = clampf(1.0f - std::max(0.0f, len2(ex, ey) - 0.38f) * 1.1f, 0.46f, 1.0f);
            float ew = std::max(0.02f, sp_ew_.x * es * fore);
            float eh = std::max(0.025f, sp_eh_.x * es * clampf(open, 0.0f, 1.2f));
            float vis = 1.0f;
            float persp_x = 1.0f, persp_y = 1.0f;
            if (has_tumble) {
                float cp = cosf(tb_phi), sp = sinf(tb_phi);
                float z = sqrtf(std::max(0.04f, 1.0f - ex * ex - ey * ey));
                float u = ex * ca + ey * sa;
                float v = -ex * sa + ey * ca;
                float v2 = v * cp + z * sp;
                float z2 = -v * sp + z * cp;
                float nl = len2(v, z);
                float nz0 = nl > 1e-4f ? (z / nl) : 1.0f;
                float nz = nl > 1e-4f ? (z2 / nl) : 1.0f;
                float face = nz / std::max(nz0, 0.2f);
                float persp = 1.0f + 0.85f * clampf(sinf(tb_phi * spin_dir_) * 1.6f, 0.0f, 1.0f) * clampf(nz * 2.2f, 0.0f, 1.0f);
                vis = clampf(nz * 5.0f, 0.0f, 1.0f);
                ex = u * ca - v2 * sa;
                ey = u * sa + v2 * ca;
                persp_x = persp;
                persp_y = persp * clampf(face, 0.05f, 1.3f);
            }
            if (vis <= 0.02f) return;

            EyePlan &ep = pl.eyes[idx];
            ep.active = true;
            body_to_screen(ex, ey, ep.sx, ep.sy);
            ep.hx = ew * 0.5f * persp_x * sx * kUnitPx;
            ep.hy = eh * 0.5f * persp_y * sy * kUnitPx;
            ep.rad = std::min(ep.hx, ep.hy);
            ep.inner_hx = std::max(0.0f, ep.hx - ep.rad);
            ep.inner_hy = std::max(0.0f, ep.hy - ep.rad);
            float erot_rad = (sp_erot_.x + lx * 6.0f - side * sp_emirror_.x) * kDeg + base_rot;
            ep.cr = cosf(erot_rad);
            ep.sr = sinf(erot_rad);
            ep.alpha = eye_op * vis;
            ep.draw_arch = (happy_c > 0.5f) && (open > 0.5f) && !has_tumble;

            float bound = std::max(ep.hx, ep.hy) * 1.55f + 5.0f;
            ep.x0 = std::max(0, (int)floorf(ep.sx - bound));
            ep.x1 = std::min(kWidth - 1, (int)ceilf(ep.sx + bound));
            ep.y0 = std::max(0, (int)floorf(ep.sy - bound));
            ep.y1 = std::min(kHeight - 1, (int)ceilf(ep.sy + bound));

            if (ep.draw_arch) {
                float aw = ep.hx * 1.08f;
                float ah = std::max(5.0f, ep.hx * 0.55f);
                ep.arch_thick = std::max(2.6f, ep.hx * 0.28f);
                for (int i = 0; i <= 6; ++i) {
                    float t = i / 6.0f, u = 1.0f - t;
                    float lx0 = u * u * (-aw) + t * t * aw;
                    float ly0 = u * u * (ah * 0.45f) + 2.0f * u * t * (-ah * 0.9f) + t * t * (ah * 0.45f);
                    ep.arch_x[i] = ep.sx + lx0 * ep.cr - ly0 * ep.sr;
                    ep.arch_y[i] = ep.sy + lx0 * ep.sr + ly0 * ep.cr;
                }
            }
        };
        setup_eye(0, -1.0f, sp_open_l_.x);
        setup_eye(1,  1.0f, sp_open_r_.x);
    }

    // 4b. Dizzy spiral eyes + orbiting sparkles
    float dizzy = clampf(sp_dizzy_.x, 0.0f, 1.0f);
    if (dizzy > 0.03f && !has_tumble) {
        const float es = sp_eye_scale_.x;
        const float ecx = sp_eye_ax_.x;
        const float ecy = sp_eye_ay_.x + sp_edy_.x;
        const float gap = sp_egap_.x * es;
        const float radius = 0.19f * es * (0.55f + 0.45f * dizzy);
        const float line_px = std::max(1.5f, 0.022f * kUnitPx * sc);
        constexpr int kSeg = 30;
        constexpr float kTurns = 2.4f;
        for (int e = 0; e < 2; ++e) {
            const float side = e == 0 ? -1.0f : 1.0f;
            const float cxu = ecx + side * gap * 0.5f;
            const float spin = time_s_ * 7.5f * side;
            float prev_x = 0.0f, prev_y = 0.0f;
            for (int i = 0; i <= kSeg; ++i) {
                const float u = (float)i / (float)kSeg;
                const float a = u * kTurns * kTau + spin;
                const float r = radius * (0.08f + 0.92f * u);
                float px, py;
                body_to_screen(cxu + cosf(a) * r, ecy + sinf(a) * r, px, py);
                if (i > 0) {
                    push_capsule(prev_x, prev_y, px, py, line_px, pl.eye_r, pl.eye_g, pl.eye_b, dizzy, true);
                }
                prev_x = px;
                prev_y = py;
            }
        }
        for (int k = 0; k < 3; ++k) {
            const float a = time_s_ * 3.2f + (float)k * (kTau / 3.0f);
            const float depth = 0.7f + 0.3f * sinf(a);
            float px, py;
            body_to_screen(cosf(a) * 0.62f, -1.16f + sinf(a) * 0.12f, px, py);
            const float arm = 6.5f * depth * dizzy;
            push_capsule(px - arm, py, px + arm, py, 1.4f, 255, 214, 70, 1.0f, true);
            push_capsule(px, py - arm, px, py + arm, 1.4f, 255, 214, 70, 1.0f, true);
            push_circle(px, py, 2.2f * depth * dizzy, 255, 214, 70, 1.0f);
        }
    }

    // 4c. Grumpy anger mark beside the head
    if (mood_ == MOOD_GRUMPY) {
        const float env = clampf(mood_t_ / 0.12f, 0.0f, 1.0f) *
                          (mood_until_ >= 0.0f ? clampf((mood_until_ - time_s_) / 0.4f, 0.0f, 1.0f) : 1.0f);
        if (env > 0.02f) {
            float mx, my;
            body_to_screen(0.86f, -0.86f, mx, my);
            const float s = 13.0f * (1.0f + 0.1f * sinf(time_s_ * 9.0f)) * env;
            for (int q = 0; q < 4; ++q) {
                const float qx = (q & 1) ? 1.0f : -1.0f;
                const float qy = (q & 2) ? 1.0f : -1.0f;
                // Arc of a circle centred out at the quadrant corner, facing the mark's centre.
                const float ccx = mx + qx * 1.12f * s, ccy = my + qy * 1.12f * s;
                const float face = atan2f(-qy, -qx);
                constexpr int kArcSeg = 5;
                constexpr float kHalfSpan = 0.5f;
                float prev_x = 0.0f, prev_y = 0.0f;
                for (int i = 0; i <= kArcSeg; ++i) {
                    const float a = face - kHalfSpan + (2.0f * kHalfSpan) * (float)i / (float)kArcSeg;
                    const float ax = ccx + cosf(a) * 0.9f * s, ay = ccy + sinf(a) * 0.9f * s;
                    if (i > 0) push_capsule(prev_x, prev_y, ax, ay, 1.8f, 235, 60, 72, 1.0f, true);
                    prev_x = ax;
                    prev_y = ay;
                }
            }
        }
    }

    // 5. Thinking side dots
    float dots = clampf(sp_dots_.x, 0.0f, 1.2f);
    if (dots > 0.02f) {
        const float phases[2] = {0.0f, -4.2f};
        const float sides[2] = {-1.0f, 1.0f};
        for (int i = 0; i < 2; ++i) {
            float wave = 0.5f + 0.5f * sinf(time_s_ * 7.5f + phases[i]);
            float dx = scr_cx + sides[i] * 0.60f * dots * kUnitPx;
            float dy = scr_cy - wave * 0.12f * kUnitPx;
            float dr = 0.18f * std::min(1.0f, dots) * (0.85f + 0.25f * wave) * kUnitPx;
            push_circle(dx, dy, dr, pl.body_r, pl.body_g, pl.body_b, 0.35f + 0.65f * wave);
        }
    }

    // 6. Alert "!" bottom dot
    float bd = std::max(0.0f, sp_bang_dot_.x);
    if (bd > 0.02f) {
        float bx = scr_cx + (-0.03f + sp_x_.x * 0.03f) * kUnitPx;
        float by = scr_cy + (0.62f + 0.10f * bd + sp_y_.x * 0.03f) * kUnitPx;
        push_circle(bx, by, 0.19f * bd * kUnitPx, pl.body_r, pl.body_g, pl.body_b, 1.0f);
    }

    // 7. Notification badge
    float bg = std::max(0.0f, sp_badge_.x);
    if (bg > 0.02f) {
        float bx = scr_cx + 0.72f * sc * kUnitPx;
        float by = scr_cy + (-0.72f * sc + ty) * kUnitPx;
        float br = 0.22f * bg * kUnitPx;
        push_circle(bx, by, br + 3.2f, pl.bg_r, pl.bg_g, pl.bg_b, 1.0f);
        push_circle(bx, by, br, 30, 139, 240, 1.0f);
    }

    // 8. Particles (burst dots + vector 'Z')
    for (const auto &pt : particles_) {
        if (!pt.active) continue;
        float life = pt.age / pt.life;
        float px = scr_cx + pt.x * kUnitPx;
        float py = scr_cy + pt.y * kUnitPx;
        if (pt.is_heart) {
            const float grow = life < 0.15f ? life / 0.15f : (life > 0.7f ? (1.0f - life) / 0.3f : 1.0f);
            const float hs = pt.r * kUnitPx * grow;
            if (hs > 0.8f) {
                const float tilt = sinf(pt.age * 5.0f) * 0.25f;
                const float ct = cosf(tilt), st = sinf(tilt);
                auto hp = [&](float lx, float ly, float &ox, float &oy) {
                    ox = px + (lx * ct - ly * st) * hs;
                    oy = py + (lx * st + ly * ct) * hs;
                };
                // Two round lobes over a body that tapers to a point, built from rows of capsules.
                float ax, ay, bx, by;
                hp(-0.48f, -0.22f, ax, ay);
                hp(0.48f, -0.22f, bx, by);
                push_circle(ax, ay, 0.52f * hs, pt.cr, pt.cg, pt.cb, 1.0f);
                push_circle(bx, by, 0.52f * hs, pt.cr, pt.cg, pt.cb, 1.0f);
                constexpr float kRowR = 0.11f;
                for (int row = 0; row < 7; ++row) {
                    const float ly = -0.08f + row * 0.135f;
                    const float half = 0.99f * (1.0f - (ly + 0.08f) / 0.98f) - kRowR;
                    if (half <= 0.0f) break;
                    hp(-half, ly, ax, ay);
                    hp(half, ly, bx, by);
                    push_capsule(ax, ay, bx, by, kRowR * hs + 0.5f, pt.cr, pt.cg, pt.cb, 1.0f, true);
                }
            }
        } else if (pt.is_z) {
            float op = sinf(life * kPi);
            float sz = (0.11f + life * 0.11f) * kUnitPx;
            float lw = 2.4f;
            push_capsule(px - sz * 0.5f, py - sz * 0.5f, px + sz * 0.5f, py - sz * 0.5f, lw, pt.cr, pt.cg, pt.cb, op, true);
            push_capsule(px + sz * 0.5f, py - sz * 0.5f, px - sz * 0.5f, py + sz * 0.5f, lw, pt.cr, pt.cg, pt.cb, op, true);
            push_capsule(px - sz * 0.5f, py + sz * 0.5f, px + sz * 0.5f, py + sz * 0.5f, lw, pt.cr, pt.cg, pt.cb, op, true);
        } else {
            float r = pt.r * (life < 0.75f ? 1.0f : (1.0f - life) / 0.25f) * kUnitPx;
            push_circle(px, py, r, pt.cr, pt.cg, pt.cb, 1.0f);
        }
    }

    // Tight current bounding box (+4 px safety pad)
    Rect curr;
    if (cur_x0 >= cur_x1 || cur_y0 >= cur_y1) {
        curr = {0, 0, kWidth, kHeight};
    } else {
        curr.x0 = std::max(0, cur_x0 - 4);
        curr.y0 = std::max(0, cur_y0 - 4);
        curr.x1 = std::min(kWidth, cur_x1 + 4);
        curr.y1 = std::min(kHeight, cur_y1 + 4);
    }

    uint8_t status_mask = (ble_connected ? 1u : 0u) | (wifi_online ? 2u : 0u) | (manual_mode_ ? 4u : 0u);
    bool full_redraw = !has_drawn_frame_ || (theme_ != last_theme_drawn_) || (status_mask != last_status_mask_);
    has_drawn_frame_ = true;
    last_theme_drawn_ = theme_;
    last_status_mask_ = status_mask;

    Rect dirty;
    if (full_redraw) {
        dirty = {0, 0, kWidth, kHeight};
    } else {
        dirty.x0 = std::min(prev_rect_.x0, curr.x0);
        dirty.y0 = std::min(prev_rect_.y0, curr.y0);
        dirty.x1 = std::max(prev_rect_.x1, curr.x1);
        dirty.y1 = std::max(prev_rect_.y1, curr.y1);
        // Even-align X for fast 32-bit background fill
        dirty.x0 &= ~1;
        dirty.x1 = std::min(kWidth, (dirty.x1 + 1) & ~1);
    }
    prev_rect_ = curr;
    return dirty;
}

void GrokFaceEngine::render_stripe(uint16_t *dst, int x0, int y0, int w, int rows) const {
    const FramePlan &pl = plan_;
    const int x1 = x0 + w;
    const int y1 = y0 + rows;
    const bool swap_be = pl.swap_be;

    // 1. Ultra-fast 32-bit background fill (2 pixels per store)
    {
        uint32_t bg32 = ((uint32_t)pl.bg565 << 16) | pl.bg565;
        int total = w * rows;
        int pairs = total >> 1;
        uint32_t *p32 = reinterpret_cast<uint32_t *>(dst);
        for (int i = 0; i < pairs; ++i) p32[i] = bg32;
        if (total & 1) dst[total - 1] = pl.bg565;
    }

    auto draw_circle_band = [&](const CircleDraw &c) {
        int cy0 = std::max(y0, c.y0), cy1 = std::min(y1 - 1, c.y1);
        if (cy0 > cy1) return;
        int cx0 = std::max(x0, c.x0), cx1 = std::min(x1 - 1, c.x1);
        if (cx0 > cx1) return;
        const float r_out = c.r + 0.75f;
        const float r_out2 = r_out * r_out;
        const float r_in = std::max(0.0f, c.r - 0.75f);
        const float r_in2 = r_in * r_in;
        const uint32_t op = c.alpha;
        for (int y = cy0; y <= cy1; ++y) {
            float dy = (float)y + 0.5f - c.cy;
            float dy2 = dy * dy;
            uint16_t *row = dst + (y - y0) * w;
            for (int x = cx0; x <= cx1; ++x) {
                float dx = (float)x + 0.5f - c.cx;
                float d2 = dx * dx + dy2;
                if (d2 >= r_out2) continue;
                uint16_t &px = row[x - x0];
                if (d2 <= r_in2) {
                    if (op >= 254) px = c.col565;
                    else blend565_u8(px, c.r8, c.g8, c.b8, c.col565, op, swap_be);
                } else {
                    float a = clampf(r_out - sqrtf(d2), 0.0f, 1.0f);
                    uint32_t a8 = (uint32_t)(a * (float)op + 0.5f);
                    blend565_u8(px, c.r8, c.g8, c.b8, c.col565, a8, swap_be);
                }
            }
        }
    };

    auto draw_capsule_band = [&](const CapsuleDraw &cp) {
        int cy0 = std::max(y0, cp.y0), cy1 = std::min(y1 - 1, cp.y1);
        if (cy0 > cy1) return;
        int cx0 = std::max(x0, cp.x0), cx1 = std::min(x1 - 1, cp.x1);
        if (cx0 > cx1) return;
        const float r_out = cp.r + 0.75f;
        const float r_out2 = r_out * r_out;
        const float r_in = std::max(0.0f, cp.r - 0.75f);
        const float r_in2 = r_in * r_in;
        const uint32_t op = cp.alpha;
        for (int y = cy0; y <= cy1; ++y) {
            float pay = (float)y + 0.5f - cp.ay;
            uint16_t *row = dst + (y - y0) * w;
            for (int x = cx0; x <= cx1; ++x) {
                float pax = (float)x + 0.5f - cp.ax;
                float h = clampf((pax * cp.bax + pay * cp.bay) * cp.inv_len2, 0.0f, 1.0f);
                float dx = pax - cp.bax * h;
                float dy = pay - cp.bay * h;
                float d2 = dx * dx + dy * dy;
                if (d2 >= r_out2) continue;
                uint16_t &px = row[x - x0];
                if (d2 <= r_in2) {
                    if (op >= 254) px = cp.col565;
                    else blend565_u8(px, cp.r8, cp.g8, cp.b8, cp.col565, op, swap_be);
                } else {
                    float a = clampf(r_out - sqrtf(d2), 0.0f, 1.0f);
                    uint32_t a8 = (uint32_t)(a * (float)op + 0.5f);
                    blend565_u8(px, cp.r8, cp.g8, cp.b8, cp.col565, a8, swap_be);
                }
            }
        }
    };

    // 2. Back half of 3D orbital trails
    for (int i = 0; i < pl.capsule_count; ++i) {
        if (!pl.capsules[i].front) draw_capsule_band(pl.capsules[i]);
    }

    // 3. Body silhouette scanline rasterizer (precomputed edges, 2x vertical + exact horizontal AA, opaque interior fast path)
    int by0 = std::max(y0, pl.body_y0);
    int by1 = std::min(y1 - 1, pl.body_y1);
    const bool body_hits = (by0 <= by1) && (pl.body_x0 < x1) && (pl.body_x1 >= x0);

    if (body_hits) {
        // Clear coverage ONLY for rows inside this stripe that overlap the body
        memset(cov_band_ + (size_t)(by0 - y0) * w, 0, (size_t)(by1 - by0 + 1) * w);
        float xs[32];
        uint16_t accum[kWidth];

        for (int y = by0; y <= by1; ++y) {
            int row_min_x = w, row_max_x = -1;
            memset(accum, 0, (size_t)w * sizeof(uint16_t));

            for (int sub = 0; sub < 2; ++sub) {
                float sy_pos = (float)y + (sub == 0 ? 0.25f : 0.75f);
                int n_cross = 0;
                for (int e = 0; e < pl.edge_count; ++e) {
                    const PolyEdge &ed = pl.edges[e];
                    if (sy_pos >= ed.y0 && sy_pos < ed.y1) {
                        float ix = ed.x0 + (sy_pos - ed.y0) * ed.dx_dy;
                        if (n_cross < 32) xs[n_cross++] = ix;
                    }
                }
                if (n_cross < 2) continue;
                for (int a = 1; a < n_cross; ++a) {
                    float key = xs[a];
                    int b = a - 1;
                    while (b >= 0 && xs[b] > key) { xs[b + 1] = xs[b]; --b; }
                    xs[b + 1] = key;
                }
                for (int k = 0; k + 1 < n_cross; k += 2) {
                    float xl = clampf(xs[k] - (float)x0, 0.0f, (float)w);
                    float xr = clampf(xs[k + 1] - (float)x0, 0.0f, (float)w);
                    if (xr <= xl) continue;
                    int ix0 = (int)xl;
                    int ix1 = (int)xr;
                    if (ix0 < row_min_x) row_min_x = ix0;
                    if (ix1 > row_max_x) row_max_x = std::min(w - 1, ix1);
                    if (ix0 == ix1) {
                        if (ix0 < w) accum[ix0] += (uint16_t)((xr - xl) * 128.0f + 0.5f);
                    } else {
                        if (ix0 < w) accum[ix0] += (uint16_t)(((float)(ix0 + 1) - xl) * 128.0f + 0.5f);
                        int fill_end = std::min(w, ix1);
                        for (int x = ix0 + 1; x < fill_end; ++x) accum[x] += 128;
                        if (ix1 < w) accum[ix1] += (uint16_t)((xr - (float)ix1) * 128.0f + 0.5f);
                    }
                }
            }

            if (row_min_x > row_max_x) continue;
            uint16_t *row = dst + (y - y0) * w;
            uint8_t *cov = cov_band_ + (y - y0) * w;
            for (int x = row_min_x; x <= row_max_x; ++x) {
                uint16_t ac = accum[x];
                if (ac == 0) continue;
                if (ac >= 254) {
                    // Fast opaque interior path (98% of body pixels -> zero alpha blend!)
                    cov[x] = 255;
                    row[x] = pl.body565;
                } else {
                    cov[x] = (uint8_t)ac;
                    blend565_u8(row[x], pl.body_r, pl.body_g, pl.body_b, pl.body565, ac, swap_be);
                }
            }
        }

        // 4. Soft rosy cheek blush clipped to body coverage
        const uint16_t blush565 = pack565(255, 110, 150, swap_be);
        for (int b = 0; b < 2; ++b) {
            const BlushPlan &bp = pl.blush[b];
            if (!bp.active) continue;
            int ry0 = std::max(by0, bp.y0), ry1 = std::min(by1, bp.y1);
            int rx0 = std::max(x0, bp.x0), rx1 = std::min(x1 - 1, bp.x1);
            if (ry0 > ry1 || rx0 > rx1) continue;
            for (int y = ry0; y <= ry1; ++y) {
                float ny = ((float)y - bp.cy) * bp.inv_ry;
                float ny2 = ny * ny;
                if (ny2 >= 1.0f) continue;
                uint16_t *row = dst + (y - y0) * w;
                const uint8_t *cov = cov_band_ + (y - y0) * w;
                for (int x = rx0; x <= rx1; ++x) {
                    uint8_t c8 = cov[x - x0];
                    if (c8 == 0) continue;
                    float nx = ((float)x - bp.cx) * bp.inv_rx;
                    float d2 = nx * nx + ny2;
                    if (d2 >= 1.0f) continue;
                    float m = 1.0f - d2;
                    uint32_t a8 = (uint32_t)(m * m * bp.alpha * (float)c8 + 0.5f);
                    blend565_u8(row[x - x0], 255, 110, 150, blush565, a8, swap_be);
                }
            }
        }

        // 5. Eyes clipped cleanly to body coverage (fast interior path skips sqrtf on ~85% of eye pixels!)
        for (int e = 0; e < 2; ++e) {
            const EyePlan &ep = pl.eyes[e];
            if (!ep.active) continue;
            int ry0 = std::max(by0, ep.y0), ry1 = std::min(by1, ep.y1);
            int rx0 = std::max(x0, ep.x0), rx1 = std::min(x1 - 1, ep.x1);
            if (ry0 > ry1 || rx0 > rx1) continue;

            if (ep.draw_arch) {
                const float r_out = ep.arch_thick + 0.75f;
                const float r_out2 = r_out * r_out;
                for (int y = ry0; y <= ry1; ++y) {
                    float py = (float)y + 0.5f;
                    uint16_t *row = dst + (y - y0) * w;
                    const uint8_t *cov = cov_band_ + (y - y0) * w;
                    for (int x = rx0; x <= rx1; ++x) {
                        uint8_t c8 = cov[x - x0];
                        if (c8 == 0) continue;
                        float px = (float)x + 0.5f;
                        float best_d2 = r_out2;
                        for (int s = 0; s < 6; ++s) {
                            float pax = px - ep.arch_x[s], pay = py - ep.arch_y[s];
                            float bax = ep.arch_x[s + 1] - ep.arch_x[s];
                            float bay = ep.arch_y[s + 1] - ep.arch_y[s];
                            float denom = bax * bax + bay * bay;
                            float h = denom > 1e-6f ? clampf((pax * bax + pay * bay) / denom, 0.0f, 1.0f) : 0.0f;
                            float dx = pax - bax * h, dy = pay - bay * h;
                            float d2 = dx * dx + dy * dy;
                            if (d2 < best_d2) best_d2 = d2;
                        }
                        if (best_d2 < r_out2) {
                            float a = clampf(r_out - sqrtf(best_d2), 0.0f, 1.0f);
                            uint32_t a8 = (uint32_t)(a * ep.alpha * (float)c8 + 0.5f);
                            blend565_u8(row[x - x0], pl.eye_r, pl.eye_g, pl.eye_b, pl.eye565, a8, swap_be);
                        }
                    }
                }
            } else {
                const float hx_out = ep.hx + 0.75f;
                const float hy_out = ep.hy + 0.75f;
                const float hx_in = ep.hx - 0.75f;
                const float hy_in = ep.hy - 0.75f;
                const uint32_t op_u8 = (uint32_t)(ep.alpha * 255.0f + 0.5f);
                for (int y = ry0; y <= ry1; ++y) {
                    float dy = (float)y + 0.5f - ep.sy;
                    float dx0 = (float)rx0 + 0.5f - ep.sx;
                    float rlx = dx0 * ep.cr + dy * ep.sr;
                    float rly = -dx0 * ep.sr + dy * ep.cr;
                    uint16_t *row = dst + (y - y0) * w;
                    const uint8_t *cov = cov_band_ + (y - y0) * w;
                    for (int x = rx0; x <= rx1; ++x, rlx += ep.cr, rly -= ep.sr) {
                        uint8_t c8 = cov[x - x0];
                        if (c8 == 0) continue;
                        float ax = fabsf(rlx), ay = fabsf(rly);
                        if (ax >= hx_out || ay >= hy_out) continue;
                        float qx = ax - ep.inner_hx;
                        float qy = ay - ep.inner_hy;
                        if (qx <= 0.0f && ay <= hy_in) {
                            // Fast straight-interior pixel (skip sqrtf!)
                            if (c8 == 255 && op_u8 >= 254) row[x - x0] = pl.eye565;
                            else blend565_u8(row[x - x0], pl.eye_r, pl.eye_g, pl.eye_b, pl.eye565, (op_u8 * c8 + 127) >> 8, swap_be);
                            continue;
                        }
                        if (qy <= 0.0f && ax <= hx_in) {
                            if (c8 == 255 && op_u8 >= 254) row[x - x0] = pl.eye565;
                            else blend565_u8(row[x - x0], pl.eye_r, pl.eye_g, pl.eye_b, pl.eye565, (op_u8 * c8 + 127) >> 8, swap_be);
                            continue;
                        }
                        float d;
                        if (qx > 0.0f && qy > 0.0f) {
                            d = sqrtf(qx * qx + qy * qy) - ep.rad;
                        } else {
                            d = (qx > qy ? qx : qy) - ep.rad;
                        }
                        if (d < 0.75f) {
                            float a = clampf(0.75f - d, 0.0f, 1.0f);
                            uint32_t a8 = (uint32_t)(a * ep.alpha * (float)c8 + 0.5f);
                            blend565_u8(row[x - x0], pl.eye_r, pl.eye_g, pl.eye_b, pl.eye565, a8, swap_be);
                        }
                    }
                }
            }
        }
    }

    // 6. Circles (Thinking side dots, Alert '!' dot, Notify badge, burst particles)
    for (int i = 0; i < pl.circle_count; ++i) {
        draw_circle_band(pl.circles[i]);
    }

    // 7. Front half of 3D orbital trails + Sleeping 'Z' particles
    for (int i = 0; i < pl.capsule_count; ++i) {
        if (pl.capsules[i].front) draw_capsule_band(pl.capsules[i]);
    }

    // 8. Corner status dots (only evaluated if this stripe touches y < 16)
    if (y0 < 16) {
        auto draw_corner_dot = [&](float cx, float cy, uint8_t r, uint8_t g, uint8_t b, uint8_t op) {
            CircleDraw d = {};
            d.cx = cx; d.cy = cy; d.r = 2.5f;
            d.r8 = r; d.g8 = g; d.b8 = b;
            d.alpha = op;
            d.col565 = pack565(r, g, b, swap_be);
            d.x0 = (int)(cx - 4); d.x1 = (int)(cx + 4);
            d.y0 = (int)(cy - 4); d.y1 = (int)(cy + 4);
            draw_circle_band(d);
        };
        if (pl.ble_connected) draw_corner_dot(kWidth - 10.0f, 10.0f, 56, 215, 255, 217);
        if (pl.wifi_online)   draw_corner_dot(kWidth - 20.0f, 10.0f, 54, 214, 118, 191);
        if (manual_mode_)     draw_corner_dot(10.0f, 10.0f, 255, 185, 50, 217);
    }
}

void GrokFaceEngine::render_rgb565(uint16_t *fb, bool byte_swap_for_spi, bool ble_connected, bool wifi_online) {
    has_drawn_frame_ = false;
    prepare_frame(byte_swap_for_spi, ble_connected, wifi_online);
    for (int y = 0; y < kHeight; y += kMaxStripeRows) {
        int rows = std::min(kMaxStripeRows, kHeight - y);
        render_stripe(fb + (size_t)y * kWidth, 0, y, kWidth, rows);
    }
}

}  // namespace grok
