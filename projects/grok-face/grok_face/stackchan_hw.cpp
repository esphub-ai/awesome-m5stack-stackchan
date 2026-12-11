#include "stackchan_hw.hpp"

#include "bmi270_config.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "driver/uart.h"
#include "esp_heap_caps.h"
#include "esp_lcd_ili9341.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"

namespace grok {

static const char *TAG = "STACKCHAN_HW";

namespace {

// Exact M5Stack StackChan board pins & I2C addresses (verified against m5stack/StackChan)
static constexpr i2c_port_t kI2cPort = I2C_NUM_1;
static constexpr gpio_num_t kI2cSda  = GPIO_NUM_12;
static constexpr gpio_num_t kI2cScl  = GPIO_NUM_11;

static constexpr uint8_t kAddrAxp2101 = 0x34;
static constexpr uint8_t kAddrAw9523  = 0x58;
static constexpr uint8_t kAddrFt6336  = 0x38;
static constexpr uint8_t kAddrSi12t   = 0x68;
static constexpr uint8_t kAddrPy32    = 0x6F;
static constexpr uint8_t kAddrBmi270  = 0x69;

static constexpr spi_host_device_t kSpiHost = SPI3_HOST;
static constexpr gpio_num_t kSpiMosi = GPIO_NUM_37;
static constexpr gpio_num_t kSpiSclk = GPIO_NUM_36;
static constexpr gpio_num_t kLcdCs   = GPIO_NUM_3;
static constexpr gpio_num_t kLcdDc   = GPIO_NUM_35;

static constexpr uart_port_t kServoUart = UART_NUM_1;
static constexpr int kServoTxPin        = 6;
static constexpr int kServoRxPin        = 7;
static constexpr int kServoBaud         = 1000000;

struct LcdCmd {
    uint8_t cmd;
    uint8_t data[15];
    uint8_t len;
    uint16_t delay_ms;
};

static constexpr LcdCmd kIli9342eInit[] = {
    {0xDD, {0x01}, 1, 0},
    {0x3A, {0x55}, 1, 0},
    {0x21, {}, 0, 0},
    {0x36, {0x08}, 1, 0},
    {0xD5, {0x00}, 1, 0},
    {0xB1, {0x22}, 1, 0},
    {0xC8, {0x38}, 1, 0},
    {0xCB, {0x1C}, 1, 0},
    {0xC9, {0x1A}, 1, 0},
    {0xCA, {0x1A}, 1, 0},
    {0xB7, {0x5A, 0x41, 0x11, 0x19}, 4, 0},
    {0xE4, {0x04, 0x08, 0x11, 0x06, 0x12, 0x07, 0x3A, 0x76, 0x47, 0x07, 0x0F, 0x0A, 0x11, 0x19, 0x05}, 15, 0},
    {0xE5, {0x02, 0x03, 0x07, 0x06, 0x12, 0x07, 0x36, 0x5F, 0x48, 0x06, 0x10, 0x0C, 0x16, 0x14, 0x09}, 15, 0},
    {0x11, {}, 0, 120},
    {0x29, {}, 0, 120},
};

}  // namespace

esp_err_t StackChanHW::i2c_write_reg(void *dev, uint8_t reg, uint8_t val) {
    if (!dev) return ESP_ERR_INVALID_STATE;
    uint8_t buf[2] = {reg, val};
    return i2c_master_transmit(static_cast<i2c_master_dev_handle_t>(dev), buf, 2, 100);
}

esp_err_t StackChanHW::i2c_write_bytes(void *dev, uint8_t reg, const uint8_t *data, size_t len) {
    if (!dev || len == 0 || len > 64) return ESP_ERR_INVALID_ARG;
    uint8_t buf[65];
    buf[0] = reg;
    memcpy(buf + 1, data, len);
    return i2c_master_transmit(static_cast<i2c_master_dev_handle_t>(dev), buf, len + 1, 150);
}

esp_err_t StackChanHW::i2c_read_regs(void *dev, uint8_t reg, uint8_t *buf, size_t len) {
    if (!dev) return ESP_ERR_INVALID_STATE;
    return i2c_master_transmit_receive(static_cast<i2c_master_dev_handle_t>(dev), &reg, 1, buf, len, 100);
}

static void *add_i2c_dev(i2c_master_bus_handle_t bus, uint8_t addr, uint32_t freq_hz) {
    i2c_device_config_t cfg = {};
    cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    cfg.device_address = addr;
    cfg.scl_speed_hz = freq_hz;
    i2c_master_dev_handle_t dev = nullptr;
    if (i2c_master_bus_add_device(bus, &cfg, &dev) != ESP_OK) {
        return nullptr;
    }
    return dev;
}

esp_err_t StackChanHW::init() {
    // 1. I2C1 bus (SDA=12, SCL=11)
    i2c_master_bus_config_t bus_cfg = {};
    bus_cfg.i2c_port = kI2cPort;
    bus_cfg.sda_io_num = kI2cSda;
    bus_cfg.scl_io_num = kI2cScl;
    bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_cfg.glitch_ignore_cnt = 7;
    bus_cfg.flags.enable_internal_pullup = 1;
    i2c_master_bus_handle_t bus = nullptr;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus));
    i2c_bus_ = bus;

    dev_axp_    = add_i2c_dev(bus, kAddrAxp2101, 400000);
    dev_aw9523_ = add_i2c_dev(bus, kAddrAw9523,  400000);
    dev_ft6336_ = add_i2c_dev(bus, kAddrFt6336,  400000);
    dev_py32_   = add_i2c_dev(bus, kAddrPy32,    100000);
    dev_si12t_  = add_i2c_dev(bus, kAddrSi12t,   100000);

    init_axp2101();
    init_aw9523();
    init_display();
    set_backlight(85);
    init_py32();
    init_si12t();
    init_servos();

    ESP_LOGI(TAG, "StackChan HW ready (py32=%d, si12t=%d, servo=%d, yaw0=%d, pitch0=%d)",
             py32_ok_, si12t_ok_, servo_ok_, yaw_zero_raw_, pitch_zero_raw_);
    return ESP_OK;
}

void StackChanHW::init_axp2101() {
    uint8_t v = 0;
    if (i2c_read_regs(dev_axp_, 0x90, &v, 1) == ESP_OK) {
        i2c_write_reg(dev_axp_, 0x90, (uint8_t)(v | 0b10110100));
    }
    i2c_write_reg(dev_axp_, 0x97, (uint8_t)(0b11110 - 2));
    i2c_write_reg(dev_axp_, 0x69, 0b00110101);
    i2c_write_reg(dev_axp_, 0x30, 0b111111);
    i2c_write_reg(dev_axp_, 0x90, 0xBF);
    i2c_write_reg(dev_axp_, 0x94, 28);
    i2c_write_reg(dev_axp_, 0x95, 28);
    i2c_write_reg(dev_axp_, 0x27, 0x00); // IRQLEVEL=1.0s (long press), OFFLEVEL=4s (hard force off)
    // Enable AXP2101 PWRON short-press (bit3) & long-press (bit2) IRQs and clear stale boot flags
    uint8_t inten1 = 0;
    if (i2c_read_regs(dev_axp_, 0x41, &inten1, 1) == ESP_OK) {
        i2c_write_reg(dev_axp_, 0x41, (uint8_t)(inten1 | 0x0C));
    }
    i2c_write_reg(dev_axp_, 0x49, 0xFF);
    set_backlight(0);
}

void StackChanHW::set_backlight(uint8_t pct) {
    uint8_t v = 0;
    if (i2c_read_regs(dev_axp_, 0x90, &v, 1) != ESP_OK) return;
    if (pct == 0) {
        i2c_write_reg(dev_axp_, 0x90, (uint8_t)(v & 0x7F));
        return;
    }
    if (pct > 100) pct = 100;
    uint8_t reg_val = (uint8_t)(20 + ((uint16_t)pct * 8 / 100));
    i2c_write_reg(dev_axp_, 0x99, reg_val);
    if (!(v & 0x80)) {
        i2c_write_reg(dev_axp_, 0x90, (uint8_t)(v | 0x80));
    }
}

void StackChanHW::init_aw9523() {
    i2c_write_reg(dev_aw9523_, 0x02, 0b00000111);
    i2c_write_reg(dev_aw9523_, 0x03, 0b10001111);
    i2c_write_reg(dev_aw9523_, 0x04, 0b00011000);
    i2c_write_reg(dev_aw9523_, 0x05, 0b00001100);
    i2c_write_reg(dev_aw9523_, 0x11, 0b00010000);
    i2c_write_reg(dev_aw9523_, 0x12, 0b11111111);
    i2c_write_reg(dev_aw9523_, 0x13, 0b11111111);
    vTaskDelay(pdMS_TO_TICKS(50));
}

void StackChanHW::reset_ili9342() {
    i2c_write_reg(dev_aw9523_, 0x03, 0b10000001);
    vTaskDelay(pdMS_TO_TICKS(20));
    i2c_write_reg(dev_aw9523_, 0x03, 0b10000011);
    vTaskDelay(pdMS_TO_TICKS(10));
}

static bool IRAM_ATTR lcd_on_color_trans_done(esp_lcd_panel_io_handle_t io,
                                              esp_lcd_panel_io_event_data_t *edata,
                                              void *user_ctx) {
    (void)io;
    (void)edata;
    BaseType_t woken = pdFALSE;
    auto sem = static_cast<SemaphoreHandle_t>(user_ctx);
    if (sem) {
        xSemaphoreGiveFromISR(sem, &woken);
    }
    return woken == pdTRUE;
}

void StackChanHW::init_display() {
    SemaphoreHandle_t sem = xSemaphoreCreateBinary();
    xSemaphoreGive(sem); // initially free
    dma_done_sem_ = sem;

    const size_t stripe_bytes = (size_t)kWidth * kStripeRows * sizeof(uint16_t);
    for (int i = 0; i < 2; ++i) {
        dma_stripes_[i] = static_cast<uint16_t *>(heap_caps_malloc(stripe_bytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
        if (!dma_stripes_[i]) {
            ESP_LOGE(TAG, "Failed to alloc internal DMA stripe %d (%u bytes)", i, (unsigned)stripe_bytes);
        }
    }

    spi_bus_config_t buscfg = {};
    buscfg.mosi_io_num = kSpiMosi;
    buscfg.miso_io_num = GPIO_NUM_NC;
    buscfg.sclk_io_num = kSpiSclk;
    buscfg.quadwp_io_num = GPIO_NUM_NC;
    buscfg.quadhd_io_num = GPIO_NUM_NC;
    buscfg.max_transfer_sz = stripe_bytes + 64;
    ESP_ERROR_CHECK(spi_bus_initialize(kSpiHost, &buscfg, SPI_DMA_CH_AUTO));

    esp_lcd_panel_io_handle_t io = nullptr;
    esp_lcd_panel_io_spi_config_t io_cfg = {};
    io_cfg.cs_gpio_num = kLcdCs;
    io_cfg.dc_gpio_num = kLcdDc;
    io_cfg.spi_mode = 2;
    io_cfg.pclk_hz = 40 * 1000 * 1000;
    io_cfg.trans_queue_depth = 4;
    io_cfg.lcd_cmd_bits = 8;
    io_cfg.lcd_param_bits = 8;
    io_cfg.on_color_trans_done = lcd_on_color_trans_done;
    io_cfg.user_ctx = sem;
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(kSpiHost, &io_cfg, &io));

    esp_lcd_panel_handle_t panel = nullptr;
    esp_lcd_panel_dev_config_t pcfg = {};
    pcfg.reset_gpio_num = GPIO_NUM_NC;
    pcfg.rgb_ele_order = LCD_RGB_ELEMENT_ORDER_BGR;
    pcfg.bits_per_pixel = 16;
    ESP_ERROR_CHECK(esp_lcd_new_panel_ili9341(io, &pcfg, &panel));

    esp_lcd_panel_reset(panel);
    reset_ili9342();
    esp_lcd_panel_init(panel);

    // Detect ILI9342E panel via FT6336 controller version (firm_id==0x12, vendor==0x11)
    bool is_ili9342e = false;
    for (int attempt = 0; attempt < 5; ++attempt) {
        uint8_t mode[2] = {0x00, 0x00};
        uint8_t info[6] = {};
        if (i2c_master_transmit(static_cast<i2c_master_dev_handle_t>(dev_ft6336_), mode, 2, 100) == ESP_OK &&
            i2c_read_regs(dev_ft6336_, 0xA3, info, 6) == ESP_OK && info[0] != 0 && info[5] != 0) {
            is_ili9342e = (info[3] == 0x12 && info[5] == 0x11);
            ESP_LOGI(TAG, "FT6336: cipher=0x%02X firm=0x%02X vendor=0x%02X -> %s",
                     info[0], info[3], info[5], is_ili9342e ? "ILI9342E" : "ILI9342C");
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    if (is_ili9342e) {
        for (const auto &c : kIli9342eInit) {
            esp_lcd_panel_io_tx_param(io, c.cmd, c.len ? c.data : nullptr, c.len);
            if (c.delay_ms) vTaskDelay(pdMS_TO_TICKS(c.delay_ms));
        }
    }

    esp_lcd_panel_invert_color(panel, true);
    esp_lcd_panel_swap_xy(panel, false);
    esp_lcd_panel_mirror(panel, false, false);
    esp_lcd_panel_disp_on_off(panel, true);

    panel_io_ = io;
    panel_ = panel;
}

void StackChanHW::init_py32() {
    // PY32 IO Expander may take up to ~1s to boot
    auto bus = static_cast<i2c_master_bus_handle_t>(i2c_bus_);
    for (int i = 0; i < 6; ++i) {
        if (i2c_master_probe(bus, kAddrPy32, 100) == ESP_OK) {
            py32_ok_ = true;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(200));
    }
    if (!py32_ok_) {
        ESP_LOGW(TAG, "PY32 IO Expander (0x6F) not found; servos & RGB disabled");
        return;
    }

    auto set_bit = [&](uint8_t reg_l, uint8_t reg_h, uint8_t pin, bool val) {
        uint8_t reg = (pin < 8) ? reg_l : reg_h;
        uint8_t mask = (uint8_t)(1u << (pin < 8 ? pin : (pin - 8)));
        uint8_t cur = 0;
        i2c_read_regs(dev_py32_, reg, &cur, 1);
        cur = val ? (uint8_t)(cur | mask) : (uint8_t)(cur & ~mask);
        i2c_write_reg(dev_py32_, reg, cur);
    };

    // Pin 0: VM EN (servo power) -> output, pull-up, HIGH
    set_bit(0x03, 0x04, 0, true);
    set_bit(0x09, 0x0A, 0, true);
    set_bit(0x05, 0x06, 0, true);
    vTaskDelay(pdMS_TO_TICKS(150));

    // Pin 13: 12x RGB strip -> output, pull-up, push-pull
    set_bit(0x03, 0x04, 13, true);
    set_bit(0x09, 0x0A, 13, true);
    set_bit(0x13, 0x14, 13, false);
    i2c_write_reg(dev_py32_, 0x24, 12);  // REG_LED_CFG = 12 LEDs
    vTaskDelay(pdMS_TO_TICKS(50));
    set_rgb_all(16, 60, 120);
}

void StackChanHW::init_si12t() {
    auto bus = static_cast<i2c_master_bus_handle_t>(i2c_bus_);
    if (i2c_master_probe(bus, kAddrSi12t, 50) != ESP_OK) {
        ESP_LOGW(TAG, "Si12T head touch (0x68) not found");
        return;
    }
    // Same setup as m5stack/StackChan's Si12T driver (si12t_setup, low type, level 3).
    for (uint8_t reg = 0x0A; reg <= 0x0F; ++reg) {
        i2c_write_reg(dev_si12t_, reg, 0x00);  // all channels enabled with reference calibration
    }
    i2c_write_reg(dev_si12t_, 0x09, 0x0F);  // CTRL2: software reset
    i2c_write_reg(dev_si12t_, 0x09, 0x07);  // CTRL2: run
    i2c_write_reg(dev_si12t_, 0x08, 0x22);  // CTRL1: auto mode, FTC=01, mid/high interrupt, response 4
    for (uint8_t reg = 0x02; reg <= 0x06; ++reg) {
        i2c_write_reg(dev_si12t_, reg, 0x33);  // sensitivity level 3
    }
    si12t_ok_ = true;
}

bool StackChanHW::init_imu() {
    // BMI270 bring-up (datasheet 5.2 / Bosch SensorAPI): load the feature-engine config, then run
    // only the accelerometer at 100 Hz, +-2 g. Every transfer is bounded, so a missing or stuck
    // sensor just leaves imu_ok_ false.
    auto bus = static_cast<i2c_master_bus_handle_t>(i2c_bus_);
    if (i2c_master_probe(bus, kAddrBmi270, 50) != ESP_OK) {
        ESP_LOGW(TAG, "BMI270 IMU (0x69) not found");
        return false;
    }
    void *dev = add_i2c_dev(bus, kAddrBmi270, 400000);
    if (!dev) return false;
    auto fail = [&](const char *what) {
        ESP_LOGW(TAG, "BMI270 init failed: %s", what);
        i2c_master_bus_rm_device(static_cast<i2c_master_dev_handle_t>(dev));
        return false;
    };
    uint8_t v = 0;
    if (i2c_read_regs(dev, 0x00, &v, 1) != ESP_OK || v != 0x24) return fail("chip id");
    i2c_write_reg(dev, 0x7E, 0xB6);  // CMD: soft reset (may NACK while resetting)
    vTaskDelay(pdMS_TO_TICKS(5));
    if (i2c_write_reg(dev, 0x7C, 0x00) != ESP_OK) return fail("pwr_conf");  // advanced power save off
    vTaskDelay(pdMS_TO_TICKS(2));
    if (i2c_write_reg(dev, 0x59, 0x00) != ESP_OK) return fail("init_ctrl");  // prepare config load
    constexpr size_t kChunk = 32;
    for (size_t idx = 0; idx < sizeof(kBmi270ConfigFile); idx += kChunk) {
        const uint8_t addr[2] = {(uint8_t)((idx / 2) & 0x0F), (uint8_t)((idx / 2) >> 4)};
        if (i2c_write_bytes(dev, 0x5B, addr, 2) != ESP_OK ||
            i2c_write_bytes(dev, 0x5E, &kBmi270ConfigFile[idx], kChunk) != ESP_OK) {
            return fail("config upload");
        }
    }
    if (i2c_write_reg(dev, 0x59, 0x01) != ESP_OK) return fail("init_ctrl done");
    bool ready = false;
    for (int i = 0; i < 20 && !ready; ++i) {
        vTaskDelay(pdMS_TO_TICKS(10));
        ready = i2c_read_regs(dev, 0x21, &v, 1) == ESP_OK && (v & 0x0F) == 0x01;  // INTERNAL_STATUS: init ok
    }
    if (!ready) return fail("internal status");
    if (i2c_write_reg(dev, 0x40, 0xA8) != ESP_OK ||  // ACC_CONF: perf mode, normal avg4, 100 Hz
        i2c_write_reg(dev, 0x41, 0x00) != ESP_OK ||  // ACC_RANGE: +-2 g
        i2c_write_reg(dev, 0x7D, 0x04) != ESP_OK) {  // PWR_CTRL: accelerometer on
        return fail("accel config");
    }
    imu_ = dev;
    imu_ok_ = true;
    ESP_LOGI(TAG, "BMI270 ready");
    return true;
}

bool StackChanHW::read_accel(float &ax, float &ay, float &az) {
    if (!imu_ok_) return false;
    uint8_t raw[6];
    if (i2c_read_regs(imu_, 0x0C, raw, sizeof(raw)) != ESP_OK) return false;
    constexpr float kLsbPerG = 16384.0f;  // +-2 g
    ax = (float)(int16_t)(raw[0] | (raw[1] << 8)) / kLsbPerG;
    ay = (float)(int16_t)(raw[2] | (raw[3] << 8)) / kLsbPerG;
    az = (float)(int16_t)(raw[4] | (raw[5] << 8)) / kLsbPerG;
    return true;
}

void StackChanHW::init_servos() {
    // Load calibrated zero positions if factory firmware saved them in NVS ("servo" namespace)
    nvs_handle_t nvs;
    if (nvs_open("servo", NVS_READONLY, &nvs) == ESP_OK) {
        int32_t z1 = -1, z2 = -1;
        if (nvs_get_i32(nvs, "zero_pos_1", &z1) == ESP_OK && z1 >= 100 && z1 <= 900) {
            yaw_zero_raw_ = (int)z1;
        }
        if (nvs_get_i32(nvs, "zero_pos_2", &z2) == ESP_OK && z2 >= 100 && z2 <= 900) {
            pitch_zero_raw_ = (int)z2;
        }
        nvs_close(nvs);
    }

    uart_config_t ucfg = {};
    ucfg.baud_rate = kServoBaud;
    ucfg.data_bits = UART_DATA_8_BITS;
    ucfg.parity = UART_PARITY_DISABLE;
    ucfg.stop_bits = UART_STOP_BITS_1;
    ucfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    ucfg.source_clk = UART_SCLK_DEFAULT;

    if (uart_driver_install(kServoUart, 256, 256, 0, nullptr, 0) == ESP_OK &&
        uart_param_config(kServoUart, &ucfg) == ESP_OK &&
        uart_set_pin(kServoUart, kServoTxPin, kServoRxPin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) == ESP_OK) {
        servo_ok_ = true;
        scs_write_byte(1, 40, 1);  // Torque enable ID 1 (Yaw)
        scs_write_byte(2, 40, 1);  // Torque enable ID 2 (Pitch)
        set_servos(0.0f, 18.0f, 400);
    } else {
        ESP_LOGW(TAG, "Servo UART1 init failed");
    }
}

void StackChanHW::scs_write_byte(uint8_t id, uint8_t addr, uint8_t val) {
    if (!servo_ok_) return;
    uint8_t pkt[8];
    pkt[0] = 0xFF;
    pkt[1] = 0xFF;
    pkt[2] = id;
    pkt[3] = 4;     // length = 2 + 1(addr) + 1(val)
    pkt[4] = 0x03;  // INST_WRITE
    pkt[5] = addr;
    pkt[6] = val;
    uint8_t sum = (uint8_t)(pkt[2] + pkt[3] + pkt[4] + pkt[5] + pkt[6]);
    pkt[7] = (uint8_t)(~sum);
    uart_write_bytes(kServoUart, pkt, sizeof(pkt));
}

void StackChanHW::scs_write_pos(uint8_t id, uint16_t pos, uint16_t time_ms, uint16_t speed) {
    if (!servo_ok_) return;
    // SCSCL uses big-endian 16-bit values (End = 1)
    uint8_t pkt[13];
    pkt[0] = 0xFF;
    pkt[1] = 0xFF;
    pkt[2] = id;
    pkt[3] = 9;     // length = 2 + 1(addr) + 6(data)
    pkt[4] = 0x03;  // INST_WRITE
    pkt[5] = 42;    // SCSCL_GOAL_POSITION_L
    pkt[6] = (uint8_t)(pos >> 8);
    pkt[7] = (uint8_t)(pos & 0xFF);
    pkt[8] = (uint8_t)(time_ms >> 8);
    pkt[9] = (uint8_t)(time_ms & 0xFF);
    pkt[10] = (uint8_t)(speed >> 8);
    pkt[11] = (uint8_t)(speed & 0xFF);
    uint8_t sum = 0;
    for (int i = 2; i <= 11; ++i) sum = (uint8_t)(sum + pkt[i]);
    pkt[12] = (uint8_t)(~sum);
    uart_write_bytes(kServoUart, pkt, sizeof(pkt));
}

void StackChanHW::set_servos(float yaw_deg, float pitch_deg, uint16_t time_ms) {
    if (!servo_ok_) return;
    // Match m5stack/StackChan: 0.3125 deg per step (angle_0p1deg * 16 / 50 = angle_deg * 3.2)
    int yaw_raw = (int)lroundf((float)yaw_zero_raw_ + yaw_deg * 3.2f);
    int pitch_raw = (int)lroundf((float)pitch_zero_raw_ + pitch_deg * 3.2f);
    yaw_raw = std::clamp(yaw_raw, 120, 880);
    pitch_raw = std::clamp(pitch_raw, 625, 895);

    bool moved = false;
    if (abs(yaw_raw - last_yaw_raw_) >= 1) {
        scs_write_pos(1, (uint16_t)yaw_raw, time_ms, 0);
        last_yaw_raw_ = yaw_raw;
        moved = true;
    }
    if (abs(pitch_raw - last_pitch_raw_) >= 1) {
        scs_write_pos(2, (uint16_t)pitch_raw, time_ms, 0);
        last_pitch_raw_ = pitch_raw;
        moved = true;
    }
    if (moved) {
        last_servo_move_ms_ = (uint32_t)(esp_timer_get_time() / 1000) + time_ms;
    }
}

void StackChanHW::set_rgb_all(uint8_t r, uint8_t g, uint8_t b) {
    if (!py32_ok_) return;
    int64_t now = esp_timer_get_time();
    if (now - last_rgb_us_ < 65000) return;  // cap I2C RGB refresh at ~15 Hz
    if (abs((int)r - (int)last_rgb_r_) < 3 &&
        abs((int)g - (int)last_rgb_g_) < 3 &&
        abs((int)b - (int)last_rgb_b_) < 3) {
        return;
    }
    last_rgb_us_ = now;
    last_rgb_r_ = r; last_rgb_g_ = g; last_rgb_b_ = b;

    // Gentle brightness scaling so 12 LEDs aren't blinding on a desk
    uint8_t sr = (uint8_t)((uint16_t)r * 90 / 255);
    uint8_t sg = (uint8_t)((uint16_t)g * 90 / 255);
    uint8_t sb = (uint8_t)((uint16_t)b * 90 / 255);
    uint16_t c565 = (uint16_t)(((sr & 0xF8) << 8) | ((sg & 0xFC) << 3) | (sb >> 3));

    uint8_t data[24];
    for (int i = 0; i < 12; ++i) {
        data[i * 2 + 0] = (uint8_t)(c565 & 0xFF);
        data[i * 2 + 1] = (uint8_t)(c565 >> 8);
    }
    i2c_write_bytes(dev_py32_, 0x30, data, sizeof(data));  // REG_LED_RAM_START
    i2c_write_reg(dev_py32_, 0x24, (uint8_t)(12 | (1u << 6)));  // refreshLeds
}

void StackChanHW::poll_sensors(TouchSample &out, uint8_t &battery_pct) {
    out = {};
    // 1. FT6336 touchscreen
    uint8_t tbuf[6] = {};
    if (i2c_read_regs(dev_ft6336_, 0x02, tbuf, 6) == ESP_OK) {
        int num = tbuf[0] & 0x0F;
        if (num > 0) {
            out.screen_touched = true;
            out.screen_x = ((tbuf[1] & 0x0F) << 8) | tbuf[2];
            out.screen_y = ((tbuf[3] & 0x0F) << 8) | tbuf[4];
        }
    }

    // 2. Si12T head touch: OUTPUT1 packs three 2-bit pad intensities (pad 0 in bits 1:0)
    if (si12t_ok_) {
        uint8_t res = 0;
        if (i2c_read_regs(dev_si12t_, 0x10, &res, 1) == ESP_OK) {
            for (int i = 0; i < 3; ++i) out.head_pads[i] = (res >> (i * 2)) & 0x03;
            out.head_touched = (res & 0x3F) != 0;
        }
    }

    // 2b. BMI270 acceleration (g)
    out.accel_ok = read_accel(out.ax, out.ay, out.az);

    // 3. AXP2101 power button IRQ (ignore first 2.5s after boot so power-on press never re-triggers)
    int64_t now = esp_timer_get_time();
    uint8_t irq1 = 0;
    if (i2c_read_regs(dev_axp_, 0x49, &irq1, 1) == ESP_OK && (irq1 & 0x0C)) {
        i2c_write_reg(dev_axp_, 0x49, (uint8_t)(irq1 & 0x0C)); // write-1-to-clear
        if (now > 2500000LL) {
            if (irq1 & 0x04) out.power_long_press = true;
            if (irq1 & 0x08) out.power_short_press = true;
        }
    }

    // 4. AXP2101 battery % (poll every 5s)
    if (last_bat_us_ == 0 || (now - last_bat_us_) > 5000000LL) {
        last_bat_us_ = now;
        uint8_t lvl = 0;
        if (i2c_read_regs(dev_axp_, 0xA4, &lvl, 1) == ESP_OK && lvl <= 100) {
            cached_bat_ = lvl;
        }
    }
    battery_pct = cached_bat_;
}

void StackChanHW::power_off() {
    ESP_LOGI(TAG, "Graceful power-off requested (AXP2101 soft shutdown)");
    // 1. Release servo torque
    if (servo_ok_) {
        scs_write_byte(1, 40, 0);
        scs_write_byte(2, 40, 0);
    }
    // 2. Turn off 12 RGB LEDs and cut PY32 servo VM power (pin 0 LOW)
    if (py32_ok_) {
        uint8_t zeros[24] = {};
        i2c_write_bytes(dev_py32_, 0x30, zeros, sizeof(zeros));
        i2c_write_reg(dev_py32_, 0x24, (uint8_t)(12 | (1u << 6)));
        uint8_t cur = 0;
        if (i2c_read_regs(dev_py32_, 0x05, &cur, 1) == ESP_OK) {
            i2c_write_reg(dev_py32_, 0x05, (uint8_t)(cur & ~1u));
        }
    }
    // 3. Turn off LCD backlight and panel
    set_backlight(0);
    if (panel_) {
        esp_lcd_panel_disp_on_off(static_cast<esp_lcd_panel_handle_t>(panel_), false);
    }
    vTaskDelay(pdMS_TO_TICKS(80));
    // 4. Trigger AXP2101 soft power-off (reg 0x10 bit 0 = 1)
    uint8_t common_cfg = 0;
    if (i2c_read_regs(dev_axp_, 0x10, &common_cfg, 1) == ESP_OK) {
        i2c_write_reg(dev_axp_, 0x10, (uint8_t)(common_cfg | 0x01));
    } else {
        i2c_write_reg(dev_axp_, 0x10, 0x01);
    }
    vTaskDelay(pdMS_TO_TICKS(500));
}

uint16_t *StackChanHW::alloc_framebuffer() {
    size_t sz = (size_t)kWidth * kHeight * sizeof(uint16_t);
    uint16_t *fb = static_cast<uint16_t *>(heap_caps_malloc(sz, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!fb) {
        fb = static_cast<uint16_t *>(heap_caps_malloc(sz, MALLOC_CAP_DMA));
    }
    return fb;
}

void StackChanHW::flush_frame(const uint16_t *fb) {
    if (!panel_ || !fb) return;
    struct CopyCtx { const uint16_t *fb; };
    CopyCtx ctx{fb};
    flush_rect_pipelined(0, 0, kWidth, kHeight, [](uint16_t *dst, int x0, int y0, int w, int rows, void *p) {
        auto *c = static_cast<CopyCtx *>(p);
        for (int r = 0; r < rows; ++r) {
            memcpy(dst + (size_t)r * w, c->fb + (size_t)(y0 + r) * kWidth + x0, (size_t)w * sizeof(uint16_t));
        }
    }, &ctx);
    wait_flush_done();
}

void StackChanHW::flush_rect_pipelined(int x0, int y0, int x1, int y1, StripeRenderFn fn, void *ctx) {
    if (!panel_ || !fn) return;
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > kWidth) x1 = kWidth;
    if (y1 > kHeight) y1 = kHeight;
    int w = x1 - x0;
    if (w <= 0 || y1 <= y0) return;

    auto panel = static_cast<esp_lcd_panel_handle_t>(panel_);
    auto sem = static_cast<SemaphoreHandle_t>(dma_done_sem_);
    if (!dma_stripes_[0] || !dma_stripes_[1] || !sem) return;

    for (int y = y0; y < y1; y += kStripeRows) {
        int rows = std::min(kStripeRows, y1 - y);
        uint16_t *dst = dma_stripes_[next_stripe_idx_ & 1];
        // Render stripe into the inactive internal DMA SRAM buffer while SPI DMA sends the other buffer
        fn(dst, x0, y, w, rows, ctx);
        xSemaphoreTake(sem, pdMS_TO_TICKS(100));
        esp_err_t err = esp_lcd_panel_draw_bitmap(panel, x0, y, x1, y + rows, dst);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "draw_bitmap (%d,%d,%d,%d) failed: %s", x0, y, x1, y + rows, esp_err_to_name(err));
            xSemaphoreGive(sem);
            return;
        }
        next_stripe_idx_ ^= 1;
    }
    // Intentionally leave the final stripe in-flight so next frame's update() + prepare_frame() + stripe 0
    // overlap with the tail SPI DMA transfer (zero idle SPI gaps!).
}

void StackChanHW::wait_flush_done() {
    auto sem = static_cast<SemaphoreHandle_t>(dma_done_sem_);
    if (!sem) return;
    xSemaphoreTake(sem, pdMS_TO_TICKS(100));
    xSemaphoreGive(sem);
}

}  // namespace grok
