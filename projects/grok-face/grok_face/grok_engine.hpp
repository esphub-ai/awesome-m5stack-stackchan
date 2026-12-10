#pragma once

#include <cstdint>
#include "ble_proto.hpp"

namespace grok {

struct Spring1D {
    float val = 0.0f;
    float vel = 0.0f;
    float target = 0.0f;

    void reset(float v) {
        val = v;
        vel = 0.0f;
        target = v;
    }

    // Critically / lightly under-damped spring update
    void step(float dt, float stiffness, float damping) {
        float force = (target - val) * stiffness - vel * damping;
        vel += force * dt;
        val += vel * dt;
    }
};

struct EyeStyle {
    float width = 34.0f;      // half-width is width/2
    float height = 56.0f;     // half-height is height/2
    float curve = 0.0f;       // 0 = capsule, >0 = upward happy arch, <0 = downward sad/protect arc
    float top_lid = 0.0f;     // 0..1 top eyelid cut
    float bot_lid = 0.0f;     // 0..1 bottom eyelid cut
    float lid_tilt = 0.0f;    // radians: positive = angry inward slant, negative = sad outward slant
    float scale_y_asym = 1.0f;// asymmetry multiplier for right eye (curious look)
    float roll_bias = 0.0f;   // head roll bias in radians
    float blush = 0.0f;       // 0..1 cheek glow
    uint8_t glow_r = 32;
    uint8_t glow_g = 150;
    uint8_t glow_b = 255;
};

struct ServoCommand {
    float yaw_deg = 0.0f;    // [-75..+75]
    float pitch_deg = 18.0f; // [4..66]
};

struct RgbColor {
    uint8_t r = 0;
    uint8_t g = 0;
    uint8_t b = 0;
};

struct ControlInput {
    bool ble_connected = false;
    float pan_x = 0.0f;      // Left stick X [-1..+1]
    float tilt_y = 0.0f;     // Left stick Y [-1..+1]
    float gaze_x = 0.0f;     // Right stick X [-1..+1]
    float gaze_y = 0.0f;     // Right stick Y [-1..+1]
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

    GrokFaceEngine();

    void set_expression(grok_ble::ExpressionId expr);
    void next_expression();
    void prev_expression();
    grok_ble::ExpressionId expression() const { return expr_; }

    void trigger_blink();
    void trigger_nod();
    void trigger_bounce_wiggle();
    void trigger_center_home();

    void set_manual_mode(bool manual) { manual_mode_ = manual; }
    bool manual_mode() const { return manual_mode_; }

    void update(const ControlInput &in, float dt);

    // Renders a crisp anti-aliased 320x240 RGB565 frame (big-endian or little-endian byte order)
    void render_rgb565(uint16_t *fb, bool byte_swap_for_spi, bool ble_connected, bool wifi_online) const;

    ServoCommand servo_target() const { return servo_cmd_; }
    RgbColor ambient_rgb() const;

    // Expose rendered eye centers (for touch eye-protect hysteresis & tests)
    void eye_centers(float &lx, float &ly, float &rx, float &ry) const {
        lx = last_lx_; ly = last_ly_; rx = last_rx_; ry = last_ry_;
    }

private:
    grok_ble::ExpressionId expr_ = grok_ble::EXPR_NEUTRAL;
    bool manual_mode_ = false;
    float time_s_ = 0.0f;
    float idle_s_ = 0.0f;
    uint32_t rng_ = 0x13579BDFu;

    // 6-track springs
    Spring1D sp_gaze_x_;
    Spring1D sp_gaze_y_;
    Spring1D sp_offset_x_;
    Spring1D sp_offset_y_;
    Spring1D sp_roll_;
    Spring1D sp_scale_;
    Spring1D sp_squash_;  // >0 = wider/shorter, <0 = taller/narrower

    // Eye-shape springs
    Spring1D sp_w_;
    Spring1D sp_h_;
    Spring1D sp_curve_;
    Spring1D sp_top_lid_;
    Spring1D sp_bot_lid_;
    Spring1D sp_lid_tilt_;
    Spring1D sp_asym_;
    Spring1D sp_blush_;
    Spring1D sp_wink_l_;  // 0..1 protective left-eye closure
    Spring1D sp_wink_r_;  // 0..1 protective right-eye closure
    Spring1D sp_glow_r_;
    Spring1D sp_glow_g_;
    Spring1D sp_glow_b_;

    // Blink scheduler
    float blink_timer_ = 2.6f;
    float blink_phase_ = -1.0f; // >=0 active blink progress in seconds
    bool double_blink_pending_ = false;

    // Action clips
    float nod_t_ = -1.0f;
    float wiggle_t_ = -1.0f;
    float pet_timer_ = 0.0f;

    // Idle choreography (weighted clips like Grok Bot Idle_B / Idle_D / Idle_A + drowsy dip)
    float idle_clip_timer_ = 2.4f;
    float idle_gaze_x_ = 0.0f;
    float idle_gaze_y_ = 0.0f;
    float idle_roll_ = 0.0f;
    int idle_looks_since_wonder_ = 0;
    float drowsy_dip_t_ = -1.0f;

    // Screen-touch eye protection hysteresis
    int touch_protect_eye_ = 0; // 0=none, 1=left, 2=right

    // Servo integration (smooth virtual neck position)
    float servo_yaw_ = 0.0f;
    float servo_pitch_ = 18.0f;
    ServoCommand servo_cmd_;

    // Cached eye screen positions for touch proximity / debug
    mutable float last_lx_ = 108.0f;
    mutable float last_ly_ = 120.0f;
    mutable float last_rx_ = 212.0f;
    mutable float last_ry_ = 120.0f;

    float rand_unit();
    float rand_range(float a, float b);
    static EyeStyle style_for(grok_ble::ExpressionId id);
};

}  // namespace grok
