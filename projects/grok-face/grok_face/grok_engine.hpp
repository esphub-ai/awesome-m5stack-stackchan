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
    bool screen_touched = false;
    int screen_touch_x = -1;
    int screen_touch_y = -1;
};

class GrokFaceEngine {
public:
    static constexpr int kWidth = 320;
    static constexpr int kHeight = 240;
    static constexpr int kRingN = 72;
    static constexpr int kShapeCount = 16;
    static constexpr int kThemeCount = 8;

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

    void set_manual_mode(bool manual) { manual_mode_ = manual; }
    bool manual_mode() const { return manual_mode_; }

    void update(const ControlInput &in, float dt);

    void render_rgb565(uint16_t *fb, bool byte_swap_for_spi, bool ble_connected, bool wifi_online) const;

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

    OrbitTrail trails_[6];
    Particle particles_[24];
    uint8_t *body_cov_ = nullptr; // 320*240 coverage buffer for crisp AA clipping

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
};

}  // namespace grok
