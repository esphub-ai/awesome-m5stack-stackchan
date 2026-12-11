#pragma once

#include <cstdint>
#include "ble_proto.hpp"

namespace grok {

struct Spring1D {
    float x = 0.0f;
    float v = 0.0f;
    float t = 0.0f;
    float k = 170.0f;
    float d = 18.0f;

    void init(float val, float stiff, float damp) {
        x = val; v = 0.0f; t = val; k = stiff; d = damp;
    }
    void set(float target) { t = target; }
    void snap(float val) { x = val; t = val; v = 0.0f; }
    void kick(float vel) { v += vel; }
    void step(float dt) {
        float a = -k * (x - t) - d * v;
        v += a * dt;
        x += v * dt;
    }
};

struct ServoCommand {
    float yaw_deg = 0.0f;
    float pitch_deg = 18.0f;
};

struct RgbColor {
    uint8_t r = 0;
    uint8_t g = 0;
    uint8_t b = 0;
};

struct Rect {
    int x0 = 0;
    int y0 = 0;
    int x1 = 0;
    int y1 = 0;
};

struct ControlInput {
    bool ble_connected = false;
    float pan_x = 0.0f;
    float tilt_y = 0.0f;
    float gaze_x = 0.0f;
    float gaze_y = 0.0f;
    bool wink_left = false;
    bool wink_right = false;
    bool manual_mode = false;
    bool head_touched = false;
    int head_stroke = 0;       // one-shot: +1 stroked with the grain (forehead to back), -1 against it
    bool head_tap = false;     // one-shot: short pat without a stroke
    float head_hold_s = 0.0f;  // seconds a hand has rested on the head without stroking
    bool shaken = false;       // one-shot
    bool picked_up = false;    // one-shot
    bool put_down = false;     // one-shot
    bool screen_touched = false;
    int screen_touch_x = -1;
    int screen_touch_y = -1;
};

// Short reactions layered over the current expression; none of them moves the neck.
enum Mood : uint8_t {
    MOOD_NONE = 0,
    MOOD_CONTENT,   // stroked with the grain
    MOOD_GRUMPY,    // stroked against the grain
    MOOD_DROWSY,    // a hand resting on the head
    MOOD_DIZZY,     // shaken
    MOOD_STARTLED,  // picked up
    MOOD_COUNT,
};

class GrokFaceEngine {
public:
    static constexpr int kWidth = 320;
    static constexpr int kHeight = 240;
    static constexpr int kRingN = 72;
    static constexpr int kShapeCount = 16;
    static constexpr int kThemeCount = 8;
    static constexpr int kMaxStripeRows = 24;

    GrokFaceEngine();
    ~GrokFaceEngine();

    void set_expression(grok_ble::ExpressionId expr);
    void next_expression();
    void prev_expression();
    grok_ble::ExpressionId expression() const { return state_; }

    void set_shape(int idx, bool boing = true);
    void next_shape();
    int shape_index() const { return base_shape_; }
    const char *shape_name() const;

    void set_theme(int idx);
    void next_theme();
    int theme_index() const { return theme_; }
    const char *theme_name() const;

    void trigger_blink();
    void trigger_nod();
    void trigger_bounce_wiggle();
    void trigger_center_home();

    Mood mood() const { return mood_; }
    const char *mood_name() const;

    void set_manual_mode(bool manual) { manual_mode_ = manual; }
    bool manual_mode() const { return manual_mode_; }

    void update(const ControlInput &in, float dt);

    // High-FPS pipelined dirty-rect API (zero PSRAM, renders directly into internal DMA stripes)
    Rect prepare_frame(bool byte_swap_for_spi, bool ble_connected, bool wifi_online);
    void render_stripe(uint16_t *dst, int x0, int y0, int w, int rows) const;

    // Convenience full-frame render (used for host visual verification)
    void render_rgb565(uint16_t *fb, bool byte_swap_for_spi, bool ble_connected, bool wifi_online);

    ServoCommand servo_target() const { return servo_cmd_; }
    RgbColor ambient_rgb() const;

private:
    struct ShapeData {
        const char *name;
        float pts[kRingN * 2];
        float eye_ax, eye_ay, eye_scale;
    };

    struct OrbitTrail {
        float ux, uy, uz;
        float vx, vy, vz;
        float radius;
        float phase;
        float speed;
        float arc;
        float prec;
        float width;
        uint8_t r, g, b;
    };

    struct Particle {
        bool active = false;
        bool is_z = false;
        float x = 0, y = 0, vx = 0, vy = 0;
        float r = 0.08f;
        float age = 0, life = 1.0f, drag = 2.0f;
        uint8_t cr = 255, cg = 255, cb = 255;
        bool is_heart = false;
    };

    ShapeData shapes_[kShapeCount];
    float bang_pts_[kRingN * 2];
    float dot_pts_[kRingN * 2];

    // Live 72-vertex spring ring (jelly wobble!)
    float p_[kRingN * 2];
    float v_[kRingN * 2];
    float t_[kRingN * 2];

    grok_ble::ExpressionId state_ = grok_ble::EXPR_IDLE;
    int base_shape_ = 0;   // Circle
    int cur_shape_ = 0;
    int theme_ = 0;        // Grok Dark (crisp white on pitch black)
    bool manual_mode_ = false;
    float time_s_ = 0.0f;
    float idle_s_ = 0.0f;
    uint32_t rng_ = 0x2468ACE1u;

    // 120Hz springs (matching Grok Bot physics)
    Spring1D sp_scale_, sp_sx_, sp_sy_;
    Spring1D sp_x_, sp_y_, sp_rot_;
    Spring1D sp_look_x_, sp_look_y_;
    Spring1D sp_ew_, sp_eh_, sp_erot_, sp_edy_, sp_egap_;
    Spring1D sp_eye_op_, sp_open_l_, sp_open_r_;
    Spring1D sp_eye_ax_, sp_eye_ay_, sp_eye_scale_;
    Spring1D sp_dots_, sp_bang_dot_, sp_badge_, sp_trails_, sp_blush_;
    Spring1D sp_happy_curve_;
    Spring1D sp_emirror_;  // mirrored eye tilt in degrees (+ = inner corners down, angry)
    Spring1D sp_dizzy_;    // spiral-eye visibility 0..1

    // Touch / motion reactions
    Mood mood_ = MOOD_NONE;
    float mood_t_ = 0.0f;
    float mood_until_ = -1.0f;  // time_s_ when a timed mood ends; < 0 = untimed
    float drowsy_p_ = 0.0f;
    float last_heart_t_ = -10.0f;
    float heart_side_ = 1.0f;
    bool prev_head_touch_ = false;

    // 3D tumble spin state
    bool spin_active_ = false;
    float spin_start_ = 0.0f;
    float spin_dur_ = 1.05f;
    float spin_dir_ = 1.0f;
    float spin_turns_ = 1.0f;
    float spin_tilt_rad_ = 0.0f;
    float spin_from_phi_ = 0.0f;

    // Autonomous timers
    float next_blink_t_ = 1.8f;
    float blink_reopen_t_ = -1.0f;
    bool double_blink_ = false;
    float next_look_t_ = 1.5f;
    float next_work_morph_t_ = 0.0f;
    int work_morph_idx_ = 0;
    float next_sleep_z_t_ = 0.0f;
    float next_alert_kick_t_ = 0.0f;
    float next_trick_t_ = 8.0f;
    float pet_timer_ = 0.0f;
    bool prev_screen_touch_ = false;

    // Servo clips
    float nod_t_ = -1.0f;
    float wiggle_t_ = -1.0f;
    float servo_yaw_ = 0.0f;
    float servo_pitch_ = 18.0f;
    ServoCommand servo_cmd_;

    struct PolyEdge {
        float y0, y1;
        float x0, dx_dy;
    };

    struct BlushPlan {
        bool active = false;
        float cx = 0, cy = 0;
        float inv_rx = 0, inv_ry = 0;
        float alpha = 0;
        int x0 = 0, y0 = 0, x1 = -1, y1 = -1;
    };

    struct EyePlan {
        bool active = false;
        bool draw_arch = false;
        float sx = 0, sy = 0;
        float hx = 0, hy = 0, rad = 0;
        float inner_hx = 0, inner_hy = 0;
        float cr = 1, sr = 0;
        float alpha = 0;
        int x0 = 0, y0 = 0, x1 = -1, y1 = -1;
        float arch_x[7] = {};
        float arch_y[7] = {};
        float arch_thick = 2.6f;
    };

    struct CircleDraw {
        float cx, cy, r;
        uint8_t r8, g8, b8;
        uint8_t alpha;
        uint16_t col565;
        int x0, y0, x1, y1;
    };

    struct CapsuleDraw {
        float ax, ay, bx, by, r;
        float bax, bay, inv_len2;
        uint8_t r8, g8, b8;
        uint8_t alpha;
        uint16_t col565;
        bool front;
        int x0, y0, x1, y1;
    };

    struct FramePlan {
        bool swap_be = true;
        uint16_t bg565 = 0;
        uint16_t body565 = 0;
        uint16_t eye565 = 0;
        uint8_t bg_r = 0, bg_g = 0, bg_b = 0;
        uint8_t body_r = 250, body_g = 250, body_b = 252;
        uint8_t eye_r = 12, eye_g = 12, eye_b = 16;

        PolyEdge edges[kRingN];
        int edge_count = 0;
        int body_x0 = 0, body_y0 = 0, body_x1 = -1, body_y1 = -1;

        BlushPlan blush[2];
        EyePlan eyes[2];

        CircleDraw circles[40];
        int circle_count = 0;

        CapsuleDraw capsules[176];
        int capsule_count = 0;

        bool ble_connected = false;
        bool wifi_online = false;
    };

    OrbitTrail trails_[6];
    Particle particles_[24];
    FramePlan plan_;
    mutable uint8_t cov_band_[kWidth * kMaxStripeRows];
    Rect prev_rect_{0, 0, kWidth, kHeight};
    bool has_drawn_frame_ = false;
    int last_theme_drawn_ = -1;
    uint8_t last_status_mask_ = 0xFF;

    float rand_unit();
    float rand_range(float a, float b);
    void build_all_shapes();
    void init_trails();
    void morph_to_shape(int idx, bool boing);
    void morph_to_raw(const float *raw_pts, bool boing);
    void squash(float amount);
    void start_spin(float dir = 1.0f, float turns = 1.0f, float dur = 1.0f);
    void spawn_particle(float x, float y, float vx, float vy, float r, float life, float drag,
                        uint8_t cr, uint8_t cg, uint8_t cb, bool is_z = false);
    void spawn_burst(int count);
    void set_eye_pose(int pose_id);
    void spawn_heart();
    void start_mood(Mood m, float duration_s);
    void end_mood();
    void restore_state_pose();
    void apply_mood(float dt);
};

}  // namespace grok
