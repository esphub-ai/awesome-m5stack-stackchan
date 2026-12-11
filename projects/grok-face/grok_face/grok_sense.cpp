#include "grok_sense.hpp"

#include <algorithm>
#include <cmath>

namespace grok {

namespace {

// Head strip (m5stack/StackChan hal_head_touch.cpp: swipe_threshold = 40).
constexpr int kSwipeTravel = 40;
constexpr uint32_t kTapMaxMs = 600;
constexpr int kReleaseSamples = 2;  // ignore single-sample dropouts while a finger slides

// Shake (m5stack/StackChan hal_imu.cpp: 16 m/s^2 summed per-axis change, 100 ms cadence,
// 3 peaks with less than 1 s between them).
constexpr float kShakeThresholdG = 16.0f / 9.80665f;
constexpr uint32_t kShakeEvalMs = 100;
constexpr uint32_t kShakeCooldownMs = 1500;

// Pick-up / put-down.
constexpr float kStillMagDev = 0.05f;
constexpr float kStillJerk = 0.06f;
constexpr uint32_t kRestLearnMs = 1200;
constexpr uint32_t kPutdownStillMs = 2000;
constexpr float kLiftMagDev = 0.18f;
constexpr int kLiftSamples = 3;
constexpr float kTiltPickupDeg = 30.0f;
constexpr float kLowPass = 0.15f;

}  // namespace

void HeadPetTracker::update(const uint8_t pads[3], uint32_t now_ms) {
    const int total = pads[0] + pads[1] + pads[2];
    if (total > 0) {
        pos_ = ((int)pads[2] * 100 - (int)pads[0] * 100) / total;
        release_count_ = 0;
        if (!touched_) {
            touched_ = true;
            swiped_ = false;
            session_dir_ = 0;
            anchor_ = pos_;
            press_ms_ = now_ms;
            return;
        }
        const int delta = pos_ - anchor_;
        if (delta > kSwipeTravel || delta < -kSwipeTravel) {
            const int dir = delta > 0 ? 1 : -1;
            // The first stroke of a touch sets its direction; sliding back while still in
            // contact is the hand returning, not a stroke the other way.
            if (session_dir_ == 0) session_dir_ = dir;
            if (dir == session_dir_) pending_swipe_ = dir;
            swiped_ = true;
            anchor_ = pos_;
        }
        return;
    }
    if (touched_ && ++release_count_ >= kReleaseSamples) {
        touched_ = false;
        if (!swiped_ && (now_ms - press_ms_) < kTapMaxMs) pending_tap_ = true;
    }
}

float HeadPetTracker::hold_s(uint32_t now_ms) const {
    if (!touched_ || swiped_) return 0.0f;
    return (float)(now_ms - press_ms_) / 1000.0f;
}

int HeadPetTracker::take_swipe() {
    int s = pending_swipe_;
    pending_swipe_ = 0;
    return s;
}

bool HeadPetTracker::take_tap() {
    bool t = pending_tap_;
    pending_tap_ = false;
    return t;
}

void MotionSense::update(float ax, float ay, float az, uint32_t now_ms, bool suppress, bool servo_moving) {
    mag_ = sqrtf(ax * ax + ay * ay + az * az);
    if (!have_prev_) {
        have_prev_ = true;
        px_ = sx_ = lx_ = ax;
        py_ = sy_ = ly_ = ay;
        pz_ = sz_ = lz_ = az;
        lp_mag_ = mag_;
        last_eval_ms_ = now_ms;
        last_ms_ = now_ms;
        last_peak_ms_ = now_ms - 5000;
        return;
    }
    const uint32_t dt_ms = std::min<uint32_t>(now_ms - last_ms_, 100u);
    last_ms_ = now_ms;

    const float jerk = fabsf(ax - px_) + fabsf(ay - py_) + fabsf(az - pz_);
    px_ = ax; py_ = ay; pz_ = az;
    lx_ += kLowPass * (ax - lx_);
    ly_ += kLowPass * (ay - ly_);
    lz_ += kLowPass * (az - lz_);
    lp_mag_ += kLowPass * (mag_ - lp_mag_);

    // --- Shake: compare against the sample 100 ms earlier, like the factory firmware.
    const uint32_t since_eval = now_ms - last_eval_ms_;
    if (since_eval >= kShakeEvalMs) {
        const float d = fabsf(ax - sx_) + fabsf(ay - sy_) + fabsf(az - sz_);
        sx_ = ax; sy_ = ay; sz_ = az;
        last_eval_ms_ = now_ms;
        if (d > peak_jerk_) peak_jerk_ = d;
        if (d > kShakeThresholdG && (int32_t)(now_ms - shake_cooldown_until_) >= 0 &&
            (now_ms - last_peak_ms_) >= kShakeEvalMs) {
            shake_count_ = (now_ms - last_peak_ms_) < 1000 ? shake_count_ + 1 : 1;
            last_peak_ms_ = now_ms;
            if (shake_count_ >= 3) {
                shake_count_ = 0;
                pending_shake_ = true;
                shake_cooldown_until_ = now_ms + kShakeCooldownMs;
            }
        }
    }

    // --- Pick-up / put-down.
    if (servo_moving) {
        // The neck is turning the head (and the IMU with it): forget the resting pose.
        rest_valid_ = false;
        still_ms_ = 0;
        lift_count_ = 0;
        tilt_deg_ = 0.0f;
        return;
    }

    const bool still = fabsf(mag_ - lp_mag_) < kStillMagDev && jerk < kStillJerk;
    still_ms_ = still ? std::min<uint32_t>(still_ms_ + dt_ms, 60000u) : 0;

    const float ln = sqrtf(lx_ * lx_ + ly_ * ly_ + lz_ * lz_);
    if (rest_valid_ && ln > 0.3f) {
        float c = (lx_ * rx_ + ly_ * ry_ + lz_ * rz_) / ln;
        c = std::max(-1.0f, std::min(1.0f, c));
        tilt_deg_ = acosf(c) * 57.29578f;
    } else {
        tilt_deg_ = 0.0f;
    }

    auto learn_rest = [&]() {
        if (ln < 0.3f) return;
        rx_ = lx_ / ln; ry_ = ly_ / ln; rz_ = lz_ / ln;
        rest_mag_ = lp_mag_;
        rest_valid_ = true;
        tilt_deg_ = 0.0f;
    };

    if (held_) {
        if (still_ms_ >= kPutdownStillMs) {
            held_ = false;
            pending_putdown_ = true;
            learn_rest();
        }
        return;
    }

    if (still_ms_ >= kRestLearnMs) learn_rest();

    if (!rest_valid_ || suppress) {
        lift_count_ = 0;
        return;
    }
    const float dmag = fabsf(mag_ - rest_mag_);
    lift_count_ = dmag > kLiftMagDev ? lift_count_ + 1 : 0;
    if (lift_count_ >= kLiftSamples || tilt_deg_ > kTiltPickupDeg) {
        last_pickup_dmag_ = dmag;
        last_pickup_tilt_ = tilt_deg_;
        held_ = true;
        pending_pickup_ = true;
        rest_valid_ = false;
        still_ms_ = 0;
        lift_count_ = 0;
    }
}

bool MotionSense::take_shake() {
    bool v = pending_shake_;
    pending_shake_ = false;
    return v;
}

bool MotionSense::take_pickup() {
    bool v = pending_pickup_;
    pending_pickup_ = false;
    return v;
}

bool MotionSense::take_putdown() {
    bool v = pending_putdown_;
    pending_putdown_ = false;
    return v;
}

}  // namespace grok
