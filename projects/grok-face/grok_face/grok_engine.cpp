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

static inline void blend_px(uint16_t &dst, uint8_t r, uint8_t g, uint8_t b, float a, bool swap_be) {
    if (a <= 0.004f) return;
    if (a >= 0.996f) {
        dst = pack565(r, g, b, swap_be);
        return;
    }
    uint16_t p = dst;
    if (swap_be) p = (uint16_t)((p >> 8) | (p << 8));
    float pr = (float)((p >> 8) & 0xF8);
    float pg = (float)((p >> 3) & 0xFC);
    float pb = (float)((p << 3) & 0xF8);
    uint8_t nr = (uint8_t)clampf(pr + ((float)r - pr) * a, 0.0f, 255.0f);
    uint8_t ng = (uint8_t)clampf(pg + ((float)g - pg) * a, 0.0f, 255.0f);
    uint8_t nb = (uint8_t)clampf(pb + ((float)b - pb) * a, 0.0f, 255.0f);
    dst = pack565(nr, ng, nb, swap_be);
}

static void draw_aa_circle(uint16_t *fb, int w, int h, float cx, float cy, float rad,
                           uint8_t r, uint8_t g, uint8_t b, float opacity, bool swap_be) {
    if (rad <= 0.25f || opacity <= 0.01f) return;
    int x0 = std::max(0, (int)floorf(cx - rad - 1.5f));
    int x1 = std::min(w - 1, (int)ceilf(cx + rad + 1.5f));
    int y0 = std::max(0, (int)floorf(cy - rad - 1.5f));
    int y1 = std::min(h - 1, (int)ceilf(cy + rad + 1.5f));
    for (int y = y0; y <= y1; ++y) {
        float dy = (float)y + 0.5f - cy;
        uint16_t *row = fb + y * w;
        for (int x = x0; x <= x1; ++x) {
            float dx = (float)x + 0.5f - cx;
            float d = sqrtf(dx * dx + dy * dy) - rad;
            if (d < 0.75f) {
                float a = clampf(0.75f - d, 0.0f, 1.0f) * opacity;
                blend_px(row[x], r, g, b, a, swap_be);
            }
        }
    }
}

static void draw_aa_capsule(uint16_t *fb, int w, int h, float ax, float ay, float bx, float by,
                            float rad, uint8_t r, uint8_t g, uint8_t b, float opacity, bool swap_be) {
    if (rad <= 0.2f || opacity <= 0.01f) return;
    int x0 = std::max(0, (int)floorf(std::min(ax, bx) - rad - 1.5f));
    int x1 = std::min(w - 1, (int)ceilf(std::max(ax, bx) + rad + 1.5f));
    int y0 = std::max(0, (int)floorf(std::min(ay, by) - rad - 1.5f));
    int y1 = std::min(h - 1, (int)ceilf(std::max(ay, by) + rad + 1.5f));
    for (int y = y0; y <= y1; ++y) {
        uint16_t *row = fb + y * w;
        float py = (float)y + 0.5f;
        for (int x = x0; x <= x1; ++x) {
            float d = sd_segment((float)x + 0.5f, py, ax, ay, bx, by, rad);
            if (d < 0.75f) {
                float a = clampf(0.75f - d, 0.0f, 1.0f) * opacity;
                blend_px(row[x], r, g, b, a, swap_be);
            }
        }
    }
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
    body_cov_ = static_cast<uint8_t *>(malloc((size_t)kWidth * kHeight));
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
}

GrokFaceEngine::~GrokFaceEngine() {
    free(body_cov_);
    body_cov_ = nullptr;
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

void GrokFaceEngine::update(const ControlInput &in, float dt) {
    dt = clampf(dt, 0.001f, 0.05f);
    time_s_ += dt;

    bool stick_active = (fabsf(in.pan_x) > 0.06f) || (fabsf(in.tilt_y) > 0.06f) ||
                        (fabsf(in.gaze_x) > 0.06f) || (fabsf(in.gaze_y) > 0.06f) ||
                        in.wink_left || in.wink_right || in.head_touched || in.screen_touched;
    if (stick_active) idle_s_ = 0.0f;
    else idle_s_ += dt;

    // Head touch -> joyful bounce + starburst + happy blush
    if (in.head_touched) {
        if (pet_timer_ <= 0.1f) {
            sp_y_.kick(-5.0f);
            squash(-0.22f);
            spawn_burst(6);
        }
        pet_timer_ = 1.4f;
    } else if (pet_timer_ > 0.0f) {
        pet_timer_ = std::max(0.0f, pet_timer_ - dt);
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
        servo_pitch_ = clampf(servo_pitch_ + in.tilt_y * 75.0f * dt, 4.0f, 64.0f);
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
        sp_look_y_.set(clampf(-in.tilt_y * 0.70f, -1.0f, 1.0f));
        sp_x_.set(in.pan_x * 1.2f);
        sp_y_.set(-in.tilt_y * 0.9f);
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
    if (!manual_mode_ && !stick_active && state_ != grok_ble::EXPR_THINKING &&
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
    if (pet_timer_ > 0.0f) {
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

    float idle_sv_yaw = (!manual_mode_ && !stick_active) ? (sp_look_x_.x * 13.0f) : 0.0f;
    float idle_sv_pitch = (!manual_mode_ && !stick_active) ? (-sp_look_y_.x * 7.0f) : 0.0f;
    servo_cmd_.yaw_deg = clampf(servo_yaw_ + idle_sv_yaw + sv_yaw_add, -75.0f, 75.0f);
    servo_cmd_.pitch_deg = clampf(servo_pitch_ + idle_sv_pitch + sv_pitch_add, 4.0f, 66.0f);
}

RgbColor GrokFaceEngine::ambient_rgb() const {
    const ThemeSpec &th = kThemes[theme_];
    float pulse = 0.72f + 0.28f * sinf(time_s_ * 2.4f);
    if (state_ == grok_ble::EXPR_ALERT) {
        float flash = 0.4f + 0.6f * fabsf(sinf(time_s_ * 6.0f));
        return {(uint8_t)(255 * flash), (uint8_t)(38 * flash), (uint8_t)(60 * flash)};
    }
    return {
        (uint8_t)clampf(th.rgb_r * pulse, 0.0f, 255.0f),
        (uint8_t)clampf(th.rgb_g * pulse, 0.0f, 255.0f),
        (uint8_t)clampf(th.rgb_b * pulse, 0.0f, 255.0f),
    };
}

void GrokFaceEngine::render_rgb565(uint16_t *fb, bool byte_swap_for_spi, bool ble_connected, bool wifi_online) const {
    const ThemeSpec &th = kThemes[theme_];
    const uint16_t bg565 = pack565(th.bg_r, th.bg_g, th.bg_b, byte_swap_for_spi);
    for (int i = 0; i < kWidth * kHeight; ++i) fb[i] = bg565;

    // Unit-space to screen-space scale (radius 1.0 -> 82 px on 320x240)
    constexpr float kUnitPx = 84.0f;
    const float scr_cx = kWidth * 0.5f;
    const float scr_cy = kHeight * 0.5f;

    // Breathing + typing pulse
    float breathe = (state_ == grok_ble::EXPR_SLEEPING)
                        ? (1.0f + sinf(time_s_ * 1.6f) * 0.032f)
                        : (1.0f + sinf(time_s_ * 2.2f) * 0.015f);
    float sc = std::max(0.05f, sp_scale_.x) * breathe;
    if (state_ == grok_ble::EXPR_THINKING) {
        sc *= 1.0f + 0.25f * sinf(time_s_ * 7.5f - 2.1f);
    }

    // 3D tumble calculation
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

    // Helper to draw back/front half of 3D precessing orbital trails
    auto draw_trails = [&](bool front_pass) {
        float tr = clampf(sp_trails_.x, 0.0f, 1.0f);
        if (tr <= 0.02f) return;
        for (const auto &o : trails_) {
            float seg = o.arc * tr;
            constexpr int M = 18;
            float pa = o.prec * time_s_;
            float cp = cosf(pa), sp = sinf(pa);
            float prev_sx = 0, prev_sy = 0;
            bool prev_valid = false;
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
                if (is_front == front_pass && prev_valid) {
                    float fade = (float)i / (float)M;
                    draw_aa_capsule(fb, kWidth, kHeight, prev_sx, prev_sy, px, py,
                                    rad_px * (0.45f + 0.55f * fade), o.r, o.g, o.b, fade * tr, byte_swap_for_spi);
                }
                prev_sx = px; prev_sy = py;
                prev_valid = (is_front == front_pass);
            }
        }
    };

    // 1. Back half of 3D orbital trails
    draw_trails(false);

    // 2. Transform 72-point jelly silhouette to screen & scanline rasterize with 4x subpixel AA
    float vx[kRingN], vy[kRingN];
    float min_y = 1e9f, max_y = -1e9f;
    for (int i = 0; i < kRingN; ++i) {
        body_to_screen(p_[i * 2], p_[i * 2 + 1], vx[i], vy[i]);
        if (vy[i] < min_y) min_y = vy[i];
        if (vy[i] > max_y) max_y = vy[i];
    }

    uint8_t body_r = th.body_r, body_g = th.body_g, body_b = th.body_b;
    uint8_t eye_r = th.eye_r, eye_g = th.eye_g, eye_b = th.eye_b;
    if (state_ == grok_ble::EXPR_ALERT) {
        body_r = 255; body_g = 38; body_b = 60;
    }

    if (body_cov_) {
        memset(body_cov_, 0, (size_t)kWidth * kHeight);
    }

    int iy0 = std::max(0, (int)floorf(min_y));
    int iy1 = std::min(kHeight - 1, (int)ceilf(max_y));
    float xs[32];

    for (int y = iy0; y <= iy1; ++y) {
        uint16_t accum[kWidth];
        memset(accum, 0, sizeof(accum));
        for (int sub = 0; sub < 4; ++sub) {
            float sy_pos = (float)y + (sub + 0.5f) * 0.25f;
            int n_cross = 0;
            for (int i = 0, j = kRingN - 1; i < kRingN; j = i, i++) {
                float y0 = vy[j], y1 = vy[i];
                if ((y0 <= sy_pos && y1 > sy_pos) || (y1 <= sy_pos && y0 > sy_pos)) {
                    float t = (sy_pos - y0) / (y1 - y0);
                    float x = vx[j] + t * (vx[i] - vx[j]);
                    if (n_cross < 32) xs[n_cross++] = x;
                }
            }
            if (n_cross < 2) continue;
            // Insertion sort (tiny array)
            for (int a = 1; a < n_cross; ++a) {
                float key = xs[a];
                int b = a - 1;
                while (b >= 0 && xs[b] > key) { xs[b + 1] = xs[b]; --b; }
                xs[b + 1] = key;
            }
            for (int k = 0; k + 1 < n_cross; k += 2) {
                float xl = clampf(xs[k], 0.0f, (float)kWidth);
                float xr = clampf(xs[k + 1], 0.0f, (float)kWidth);
                if (xr <= xl) continue;
                int ix0 = (int)floorf(xl);
                int ix1 = (int)floorf(xr);
                if (ix0 == ix1) {
                    if (ix0 >= 0 && ix0 < kWidth) {
                        accum[ix0] += (uint16_t)lroundf((xr - xl) * 64.0f);
                    }
                } else {
                    if (ix0 >= 0 && ix0 < kWidth) {
                        accum[ix0] += (uint16_t)lroundf(((float)(ix0 + 1) - xl) * 64.0f);
                    }
                    for (int x = std::max(0, ix0 + 1); x < std::min(kWidth, ix1); ++x) {
                        accum[x] += 64;
                    }
                    if (ix1 >= 0 && ix1 < kWidth) {
                        accum[ix1] += (uint16_t)lroundf((xr - (float)ix1) * 64.0f);
                    }
                }
            }
        }
        uint16_t *row = fb + y * kWidth;
        uint8_t *cov_row = body_cov_ ? (body_cov_ + y * kWidth) : nullptr;
        for (int x = 0; x < kWidth; ++x) {
            if (accum[x] == 0) continue;
            uint8_t c8 = (uint8_t)std::min<int>(255, accum[x]);
            if (cov_row) cov_row[x] = c8;
            blend_px(row[x], body_r, body_g, body_b, (float)c8 / 255.0f, byte_swap_for_spi);
        }
    }

    // 3. Soft rosy cheek blush clipped to body (Happy / Celebrate / Petted)
    float blush = clampf(sp_blush_.x, 0.0f, 1.0f);
    float eye_op = clampf(sp_eye_op_.x, 0.0f, 1.0f);
    if (blush > 0.04f && eye_op > 0.1f && !has_tumble) {
        float es = sp_eye_scale_.x;
        float lx = clampf(sp_look_x_.x, -1.1f, 1.1f), ly = clampf(sp_look_y_.x, -1.1f, 1.1f);
        float ecx = sp_eye_ax_.x + lx * 0.34f * es;
        float ecy = sp_eye_ay_.x + ly * 0.34f * es + sp_edy_.x;
        for (int side = -1; side <= 1; side += 2) {
            float bsx, bsy;
            body_to_screen(ecx + side * 0.36f * es, ecy + 0.22f * es, bsx, bsy);
            float brx = 16.0f * sx, bry = 9.0f * sy;
            int x0 = std::max(0, (int)(bsx - brx)), x1 = std::min(kWidth - 1, (int)(bsx + brx));
            int y0 = std::max(0, (int)(bsy - bry)), y1 = std::min(kHeight - 1, (int)(bsy + bry));
            for (int y = y0; y <= y1; ++y) {
                float ny = ((float)y - bsy) / bry;
                uint16_t *row = fb + y * kWidth;
                const uint8_t *cov = body_cov_ ? (body_cov_ + y * kWidth) : nullptr;
                for (int x = x0; x <= x1; ++x) {
                    if (cov && cov[x] == 0) continue;
                    float nx = ((float)x - bsx) / brx;
                    float d2 = nx * nx + ny * ny;
                    if (d2 >= 1.0f) continue;
                    float a = (1.0f - d2) * (1.0f - d2) * blush * 0.42f * (cov ? (cov[x] / 255.0f) : 1.0f);
                    blend_px(row[x], 255, 110, 150, a, byte_swap_for_spi);
                }
            }
        }
    }

    // 4. Eyes clipped cleanly to the body silhouette (with authentic 3D sphere tumble + foreshortening!)
    if (eye_op > 0.02f) {
        float es = sp_eye_scale_.x;
        float lx = clampf(sp_look_x_.x, -1.15f, 1.15f);
        float ly = clampf(sp_look_y_.x, -1.15f, 1.15f);
        float ecx = sp_eye_ax_.x + lx * 0.34f * es;
        float ecy = sp_eye_ay_.x + ly * 0.34f * es + sp_edy_.x;
        float gap = sp_egap_.x * es;
        float happy_c = clampf(sp_happy_curve_.x, 0.0f, 1.0f);

        auto render_eye = [&](float side, float open) {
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

            float sx_e, sy_e;
            body_to_screen(ex, ey, sx_e, sy_e);
            float hx = ew * 0.5f * persp_x * sx * kUnitPx;
            float hy = eh * 0.5f * persp_y * sy * kUnitPx;
            float erot_rad = (sp_erot_.x + lx * 6.0f) * kDeg + base_rot;
            float cr = cosf(erot_rad), sr = sinf(erot_rad);

            bool draw_arch = (happy_c > 0.5f) && (open > 0.5f) && !has_tumble;
            float bound = std::max(hx, hy) * 1.6f + 6.0f;
            int x0 = std::max(0, (int)floorf(sx_e - bound));
            int x1 = std::min(kWidth - 1, (int)ceilf(sx_e + bound));
            int y0 = std::max(0, (int)floorf(sy_e - bound));
            int y1 = std::min(kHeight - 1, (int)ceilf(sy_e + bound));

            if (draw_arch) {
                // Crisp smiling "^" arc matching Grok Bot happy eyes
                float aw = hx * 1.08f;
                float ah = std::max(5.0f, hx * 0.55f);
                float thick = std::max(2.6f, hx * 0.28f);
                float pts_x[7], pts_y[7];
                for (int i = 0; i <= 6; ++i) {
                    float t = i / 6.0f, u = 1.0f - t;
                    float lx0 = u * u * (-aw) + t * t * aw;
                    float ly0 = u * u * (ah * 0.45f) + 2.0f * u * t * (-ah * 0.9f) + t * t * (ah * 0.45f);
                    pts_x[i] = sx_e + lx0 * cr - ly0 * sr;
                    pts_y[i] = sy_e + lx0 * sr + ly0 * cr;
                }
                for (int y = y0; y <= y1; ++y) {
                    uint16_t *row = fb + y * kWidth;
                    const uint8_t *cov = body_cov_ ? (body_cov_ + y * kWidth) : nullptr;
                    for (int x = x0; x <= x1; ++x) {
                        if (cov && cov[x] == 0) continue;
                        float d = 1e9f;
                        for (int i = 0; i < 6; ++i) {
                            float seg = sd_segment((float)x + 0.5f, (float)y + 0.5f, pts_x[i], pts_y[i], pts_x[i + 1], pts_y[i + 1], thick);
                            if (seg < d) d = seg;
                        }
                        if (d < 0.75f) {
                            float a = clampf(0.75f - d, 0.0f, 1.0f) * eye_op * vis * (cov ? (cov[x] / 255.0f) : 1.0f);
                            blend_px(row[x], eye_r, eye_g, eye_b, a, byte_swap_for_spi);
                        }
                    }
                }
            } else {
                float rad = std::min(hx, hy);
                for (int y = y0; y <= y1; ++y) {
                    uint16_t *row = fb + y * kWidth;
                    const uint8_t *cov = body_cov_ ? (body_cov_ + y * kWidth) : nullptr;
                    for (int x = x0; x <= x1; ++x) {
                        if (cov && cov[x] == 0) continue;
                        float dx = (float)x + 0.5f - sx_e;
                        float dy = (float)y + 0.5f - sy_e;
                        float rlx = dx * cr + dy * sr;
                        float rly = -dx * sr + dy * cr;
                        float d = sd_rbox(rlx, rly, hx, hy, rad);
                        if (d < 0.75f) {
                            float a = clampf(0.75f - d, 0.0f, 1.0f) * eye_op * vis * (cov ? (cov[x] / 255.0f) : 1.0f);
                            blend_px(row[x], eye_r, eye_g, eye_b, a, byte_swap_for_spi);
                        }
                    }
                }
            }
        };

        render_eye(-1.0f, sp_open_l_.x);
        render_eye( 1.0f, sp_open_r_.x);
    }

    // 5. Thinking 3-dot morph side dots
    float dots = clampf(sp_dots_.x, 0.0f, 1.2f);
    if (dots > 0.02f) {
        const float phases[2] = {0.0f, -4.2f};
        const float sides[2] = {-1.0f, 1.0f};
        for (int i = 0; i < 2; ++i) {
            float wave = 0.5f + 0.5f * sinf(time_s_ * 7.5f + phases[i]);
            float dx = scr_cx + sides[i] * 0.60f * dots * kUnitPx;
            float dy = scr_cy - wave * 0.12f * kUnitPx;
            float dr = 0.18f * std::min(1.0f, dots) * (0.85f + 0.25f * wave) * kUnitPx;
            draw_aa_circle(fb, kWidth, kHeight, dx, dy, dr, body_r, body_g, body_b, 0.35f + 0.65f * wave, byte_swap_for_spi);
        }
    }

    // 6. Alert "!" bottom dot
    float bd = std::max(0.0f, sp_bang_dot_.x);
    if (bd > 0.02f) {
        float bx = scr_cx + (-0.03f + sp_x_.x * 0.03f) * kUnitPx;
        float by = scr_cy + (0.62f + 0.10f * bd + sp_y_.x * 0.03f) * kUnitPx;
        draw_aa_circle(fb, kWidth, kHeight, bx, by, 0.19f * bd * kUnitPx, body_r, body_g, body_b, 1.0f, byte_swap_for_spi);
    }

    // 7. Front half of 3D orbital trails
    draw_trails(true);

    // 8. Notification badge (crisp blue circle with crisp border)
    float bg = std::max(0.0f, sp_badge_.x);
    if (bg > 0.02f) {
        float bx = scr_cx + 0.72f * sc * kUnitPx;
        float by = scr_cy + (-0.72f * sc + ty) * kUnitPx;
        float br = 0.22f * bg * kUnitPx;
        draw_aa_circle(fb, kWidth, kHeight, bx, by, br + 3.2f, th.bg_r, th.bg_g, th.bg_b, 1.0f, byte_swap_for_spi);
        draw_aa_circle(fb, kWidth, kHeight, bx, by, br, 30, 139, 240, 1.0f, byte_swap_for_spi);
    }

    // 9. Particles (starburst dots + vector 'Z' for Sleeping)
    for (const auto &pt : particles_) {
        if (!pt.active) continue;
        float life = pt.age / pt.life;
        float px = scr_cx + pt.x * kUnitPx;
        float py = scr_cy + pt.y * kUnitPx;
        if (pt.is_z) {
            float op = sinf(life * kPi);
            float sz = (0.11f + life * 0.11f) * kUnitPx;
            float lw = 2.4f;
            draw_aa_capsule(fb, kWidth, kHeight, px - sz * 0.5f, py - sz * 0.5f, px + sz * 0.5f, py - sz * 0.5f, lw, pt.cr, pt.cg, pt.cb, op, byte_swap_for_spi);
            draw_aa_capsule(fb, kWidth, kHeight, px + sz * 0.5f, py - sz * 0.5f, px - sz * 0.5f, py + sz * 0.5f, lw, pt.cr, pt.cg, pt.cb, op, byte_swap_for_spi);
            draw_aa_capsule(fb, kWidth, kHeight, px - sz * 0.5f, py + sz * 0.5f, px + sz * 0.5f, py + sz * 0.5f, lw, pt.cr, pt.cg, pt.cb, op, byte_swap_for_spi);
        } else {
            float r = pt.r * (life < 0.75f ? 1.0f : (1.0f - life) / 0.25f) * kUnitPx;
            draw_aa_circle(fb, kWidth, kHeight, px, py, r, pt.cr, pt.cg, pt.cb, 1.0f, byte_swap_for_spi);
        }
    }

    // Subtle tiny corner status dots (only 2.5px radius so they never distract from the pure character)
    if (ble_connected) {
        draw_aa_circle(fb, kWidth, kHeight, kWidth - 10.0f, 10.0f, 2.5f, 56, 215, 255, 0.85f, byte_swap_for_spi);
    }
    if (wifi_online) {
        draw_aa_circle(fb, kWidth, kHeight, kWidth - 20.0f, 10.0f, 2.5f, 54, 214, 118, 0.75f, byte_swap_for_spi);
    }
    if (manual_mode_) {
        draw_aa_circle(fb, kWidth, kHeight, 10.0f, 10.0f, 2.5f, 255, 185, 50, 0.85f, byte_swap_for_spi);
    }
}

}  // namespace grok
