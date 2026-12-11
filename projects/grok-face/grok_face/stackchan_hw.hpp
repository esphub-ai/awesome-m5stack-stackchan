#pragma once

#include <cstdint>
#include "esp_err.h"

namespace grok {

struct TouchSample {
    bool screen_touched = false;
    int screen_x = -1;
    int screen_y = -1;
    bool head_touched = false;
    uint8_t head_pads[3] = {0, 0, 0};  // Si12T per-pad intensity 0..3
    bool accel_ok = false;
    float ax = 0.0f, ay = 0.0f, az = 0.0f;  // BMI270 acceleration in g
    bool power_short_press = false;
    bool power_long_press = false;
};

class StackChanHW {
public:
    static constexpr int kWidth = 320;
    static constexpr int kHeight = 240;

    esp_err_t init();

    // Push a full 320x240 RGB565 frame (must be SPI big-endian byte-swapped)
    void flush_frame(const uint16_t *fb);

    // Zero-PSRAM pipelined dirty-rect renderer: CPU renders stripe N into internal DMA SRAM
    // while SPI DMA concurrently transmits stripe N-1!
    using StripeRenderFn = void (*)(uint16_t *dst, int x0, int y0, int w, int rows, void *ctx);
    void flush_rect_pipelined(int x0, int y0, int x1, int y1, StripeRenderFn fn, void *ctx);
    void wait_flush_done();

    static constexpr int kStripeRows = 24; // 320 * 24 * 2 = 15,360 bytes in internal DMA SRAM

    // Move yaw [-75..+75] deg and pitch [4..66] deg via Feetech SCSCL UART servos
    void set_servos(float yaw_deg, float pitch_deg, uint16_t time_ms = 28);

    // Update all 12 RGB LEDs on PY32 IO Expander
    void set_rgb_all(uint8_t r, uint8_t g, uint8_t b);

    // Poll FT6336 touchscreen + Si12T head touch + AXP2101 battery & power key
    void poll_sensors(TouchSample &out, uint8_t &battery_pct);

    // Graceful shutdown: disable servo torque, turn off LEDs & LCD, trigger AXP2101 soft power-off
    void power_off();

    uint16_t *alloc_framebuffer();

    // Bring up the BMI270 accelerometer. Call from the I/O task after init(); false if absent.
    bool init_imu();
    bool imu_ok() const { return imu_ok_; }
    bool head_touch_ok() const { return si12t_ok_; }
    // Low 32 bits of the millisecond clock when a servo position was last commanded.
    uint32_t last_servo_move_ms() const { return last_servo_move_ms_; }

private:
    void *i2c_bus_ = nullptr;
    void *dev_axp_ = nullptr;
    void *dev_aw9523_ = nullptr;
    void *dev_ft6336_ = nullptr;
    void *dev_py32_ = nullptr;
    void *dev_si12t_ = nullptr;
    void *imu_ = nullptr;
    void *panel_io_ = nullptr;
    void *panel_ = nullptr;
    void *dma_done_sem_ = nullptr;
    uint16_t *dma_stripes_[2] = {nullptr, nullptr};
    int next_stripe_idx_ = 0;

    bool py32_ok_ = false;
    bool si12t_ok_ = false;
    bool servo_ok_ = false;
    bool imu_ok_ = false;
    volatile uint32_t last_servo_move_ms_ = 0;

    int yaw_zero_raw_ = 460;
    int pitch_zero_raw_ = 620;
    int last_yaw_raw_ = -1;
    int last_pitch_raw_ = -1;

    uint8_t last_rgb_r_ = 255, last_rgb_g_ = 255, last_rgb_b_ = 255;
    int64_t last_rgb_us_ = 0;
    int64_t last_bat_us_ = 0;
    uint8_t cached_bat_ = 255;

    esp_err_t i2c_write_reg(void *dev, uint8_t reg, uint8_t val);
    esp_err_t i2c_write_bytes(void *dev, uint8_t reg, const uint8_t *data, size_t len);
    esp_err_t i2c_read_regs(void *dev, uint8_t reg, uint8_t *buf, size_t len);

    void init_axp2101();
    void set_backlight(uint8_t brightness_pct);
    void init_aw9523();
    void reset_ili9342();
    void init_display();
    void init_py32();
    void init_si12t();
    bool read_accel(float &ax, float &ay, float &az);
    void init_servos();
    void scs_write_byte(uint8_t id, uint8_t addr, uint8_t val);
    void scs_write_pos(uint8_t id, uint16_t pos, uint16_t time_ms, uint16_t speed);
};

}  // namespace grok
