#pragma once

#include <cstdint>

namespace grok {

// Head-pet gestures from the Si12T 3-pad touch strip on top of StackChan's head.
// Mirrors m5stack/StackChan's head-touch recognizer (weighted pad position, swipe at
// 40 % travel), and adds taps, hold time and repeated strokes within one touch.
class HeadPetTracker {
public:
    // pads: per-pad intensity 0..3 (pad 0 .. pad 2 along the head). Call every sample.
    void update(const uint8_t pads[3], uint32_t now_ms);

    bool touched() const { return touched_; }
    int position() const { return pos_; }  // -100 (pad 0) .. +100 (pad 2)
    // Seconds the current touch has rested without stroking; 0 when not touched or stroked.
    float hold_s(uint32_t now_ms) const;

    // One-shot events, cleared when taken.
    int take_swipe();  // +1 toward pad 2, -1 toward pad 0, 0 none
    bool take_tap();   // short touch released without a stroke

private:
    bool touched_ = false;
    bool swiped_ = false;
    int session_dir_ = 0;
    int anchor_ = 0;
    int pos_ = 0;
    int release_count_ = 0;
    uint32_t press_ms_ = 0;
    int pending_swipe_ = 0;
    bool pending_tap_ = false;
};

// Shake (ported from m5stack/StackChan's MotionDetector) plus pick-up / put-down from
// the BMI270 accelerometer, in g. Call at ~40 Hz.
class MotionSense {
public:
    // suppress: the head is being touched or the neck servos just moved, so jolts and
    // orientation changes are not the robot being lifted.
    // servo_moving: the neck is moving, so the resting orientation must be re-learned.
    void update(float ax, float ay, float az, uint32_t now_ms, bool suppress, bool servo_moving);

    bool take_shake();
    bool take_pickup();
    bool take_putdown();

    bool held() const { return held_; }
    bool rest_valid() const { return rest_valid_; }
    float magnitude() const { return mag_; }
    float rest_magnitude() const { return rest_mag_; }
    float tilt_deg() const { return tilt_deg_; }   // from the learned resting orientation
    float peak_jerk() const { return peak_jerk_; } // max 100 ms change since last read
    void reset_peak() { peak_jerk_ = 0.0f; }

    // Detection details of the last pick-up, for logs.
    float last_pickup_dmag() const { return last_pickup_dmag_; }
    float last_pickup_tilt() const { return last_pickup_tilt_; }

private:
    bool have_prev_ = false;
    float px_ = 0, py_ = 0, pz_ = 0;        // previous sample
    float sx_ = 0, sy_ = 0, sz_ = 0;        // sample at last 100 ms shake evaluation
    uint32_t last_eval_ms_ = 0;
    uint32_t last_ms_ = 0;
    float lx_ = 0, ly_ = 0, lz_ = 0;        // low-passed gravity
    float mag_ = 1.0f;
    float lp_mag_ = 1.0f;

    // shake
    int shake_count_ = 0;
    uint32_t last_peak_ms_ = 0;
    uint32_t shake_cooldown_until_ = 0;
    bool pending_shake_ = false;
    float peak_jerk_ = 0.0f;

    // pick-up / put-down
    bool rest_valid_ = false;
    float rx_ = 0, ry_ = 0, rz_ = 1;        // resting gravity direction (unit)
    float rest_mag_ = 1.0f;
    uint32_t still_ms_ = 0;
    int lift_count_ = 0;
    bool held_ = false;
    float tilt_deg_ = 0.0f;
    bool pending_pickup_ = false;
    bool pending_putdown_ = false;
    float last_pickup_dmag_ = 0.0f;
    float last_pickup_tilt_ = 0.0f;
};

}  // namespace grok
