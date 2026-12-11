#include "grok_app.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>

#include "cJSON.h"
#include "eh_agent.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "ble_proto.hpp"
#include "grok_ble.hpp"
#include "grok_engine.hpp"
#include "grok_sense.hpp"
#include "stackchan_hw.hpp"

namespace {

static const char *TAG = "GROK_APP";

static grok::StackChanHW g_hw;
static grok::GrokFaceEngine g_engine;
static grok::GrokBlePeripheral g_ble;

static volatile int g_cli_expr = -1;
static volatile int g_cli_action = 0;
static volatile bool g_req_poweroff = false;
static volatile bool g_pwr_short_evt = false;

// Shared lock-free sensor & LED state between Core 0 (I2C) and Core 1 (60+ FPS render)
static volatile bool g_hw_ready = false;
static volatile bool g_touch_screen = false;
static volatile int g_touch_x = -1;
static volatile int g_touch_y = -1;
static volatile bool g_touch_head = false;
static volatile uint8_t g_battery_pct = 255;
static volatile uint8_t g_target_rgb_r = 20;
static volatile uint8_t g_target_rgb_g = 60;
static volatile uint8_t g_target_rgb_b = 120;

// Head strokes toward pad 2 count as "with the grain" (forehead to the back of the head).
static constexpr int kGrainSign = 1;

// Touch / motion gestures: recognised on Core 0, handed to the renderer as event counters.
static grok::HeadPetTracker g_head;
static grok::MotionSense g_motion;
static volatile uint32_t g_evt_stroke_with = 0;
static volatile uint32_t g_evt_stroke_against = 0;
static volatile uint32_t g_evt_tap = 0;
static volatile uint32_t g_evt_shake = 0;
static volatile uint32_t g_evt_pickup = 0;
static volatile uint32_t g_evt_putdown = 0;
static volatile float g_head_hold_s = 0.0f;
static uint32_t g_sim_hold_start_ms = 0;
static uint32_t g_sim_hold_until_ms = 0;
static uint8_t g_last_pads[3] = {0, 0, 0};

// Real-time performance telemetry (updated every 1s)
static volatile float g_fps = 0.0f;
static volatile float g_frame_ms = 0.0f;
static volatile float g_cpu_ms = 0.0f;
static volatile int g_dirty_w = 320;
static volatile int g_dirty_h = 240;

static int cmd_grok(int argc, char **argv, eh_out_t *out) {
    if (argc >= 2) {
        if (strcmp(argv[1], "next") == 0) {
            g_cli_action = grok_ble::ACT_EXPR_NEXT;
            eh_outf(out, "ok: next expression\n");
            return 0;
        }
        if (strcmp(argv[1], "prev") == 0) {
            g_cli_action = grok_ble::ACT_EXPR_PREV;
            eh_outf(out, "ok: prev expression\n");
            return 0;
        }
        if (strcmp(argv[1], "blink") == 0) {
            g_cli_action = grok_ble::ACT_BLINK;
            eh_outf(out, "ok: blink\n");
            return 0;
        }
        if (strcmp(argv[1], "nod") == 0 || strcmp(argv[1], "shape") == 0) {
            g_cli_action = grok_ble::ACT_NOD;
            eh_outf(out, "ok: nod + next shape\n");
            return 0;
        }
        if (strcmp(argv[1], "wiggle") == 0 || strcmp(argv[1], "bounce") == 0 || strcmp(argv[1], "spin") == 0) {
            g_cli_action = grok_ble::ACT_BOUNCE_WIGGLE;
            eh_outf(out, "ok: 3D tumble spin\n");
            return 0;
        }
        if (strcmp(argv[1], "home") == 0 || strcmp(argv[1], "theme") == 0) {
            g_cli_action = grok_ble::ACT_CENTER_HOME;
            eh_outf(out, "ok: next theme + home\n");
            return 0;
        }
        if (strcmp(argv[1], "bootloader") == 0) {
            eh_outf(out, "entering EspHub Bootloader...\n");
            eh_enter_bootloader();
            return 0;
        }
        if (strcmp(argv[1], "poweroff") == 0 || strcmp(argv[1], "off") == 0) {
            eh_outf(out, "powering off StackChan...\n");
            g_req_poweroff = true;
            return 0;
        }
        for (uint8_t i = 0; i < grok_ble::EXPR_COUNT; ++i) {
            if (strcasecmp(argv[1], grok_ble::expression_name(i)) == 0) {
                g_cli_expr = (int)i;
                eh_outf(out, "ok: expr=%s\n", grok_ble::expression_name(i));
                return 0;
            }
        }
    }
    grok::ServoCommand sv = g_engine.servo_target();
    eh_outf(out, "state=%s mood=%s shape=%s theme=%s manual=%d ble=%d yaw=%.1f pitch=%.1f fps=%.1f frame=%.1fms cpu=%.1fms dirty=%dx%d iram_free=%uK iram_largest=%uK\n",
            grok_ble::expression_name((uint8_t)g_engine.expression()),
            g_engine.mood_name(),
            g_engine.shape_name(),
            g_engine.theme_name(),
            g_engine.manual_mode() ? 1 : 0,
            g_ble.is_connected() ? 1 : 0,
            sv.yaw_deg, sv.pitch_deg,
            g_fps, g_frame_ms, g_cpu_ms, g_dirty_w, g_dirty_h,
            (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024),
            (unsigned)(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL) / 1024));
    return 0;
}

static void log_sense(uint32_t now_ms) {
    ESP_LOGI(TAG,
             "sense: head=%d pads=%u/%u/%u pos=%d hold=%.1fs imu=%d |a|=%.3fg rest=%d rest|a|=%.3fg tilt=%.1f held=%d "
             "peak100ms=%.2fg servo_idle_ms=%ld mood=%s expr=%s",
             g_head.touched() ? 1 : 0, g_last_pads[0], g_last_pads[1], g_last_pads[2], g_head.position(),
             (double)g_head.hold_s(now_ms), g_hw.imu_ok() ? 1 : 0, (double)g_motion.magnitude(),
             g_motion.rest_valid() ? 1 : 0, (double)g_motion.rest_magnitude(), (double)g_motion.tilt_deg(),
             g_motion.held() ? 1 : 0, (double)g_motion.peak_jerk(), (long)(int32_t)(now_ms - g_hw.last_servo_move_ms()),
             g_engine.mood_name(), grok_ble::expression_name((uint8_t)g_engine.expression()));
    g_motion.reset_peak();
}

// EspHub messages ({"grok": "<cmd>"}) for remote testing: "sense" logs the sensors, the others
// replay a gesture as if it had been felt: stroke_with, stroke_against, tap, hold (+ "seconds"),
// shake, pickup, putdown.
static void poll_messages(uint32_t now_ms) {
    char *raw = eh_message_receive();
    if (!raw) return;
    cJSON *root = cJSON_Parse(raw);
    free(raw);
    if (!root) return;
    const cJSON *payload = cJSON_GetObjectItemCaseSensitive(root, "payload");
    const char *cmd = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(payload, "grok"));
    if (cmd) {
        bool known = true;
        if (strcmp(cmd, "sense") == 0) {
            log_sense(now_ms);
        } else if (strcmp(cmd, "stroke_with") == 0) {
            g_evt_stroke_with = g_evt_stroke_with + 1;
        } else if (strcmp(cmd, "stroke_against") == 0) {
            g_evt_stroke_against = g_evt_stroke_against + 1;
        } else if (strcmp(cmd, "tap") == 0) {
            g_evt_tap = g_evt_tap + 1;
        } else if (strcmp(cmd, "hold") == 0) {
            const cJSON *secs = cJSON_GetObjectItemCaseSensitive(payload, "seconds");
            float s = cJSON_IsNumber(secs) ? (float)secs->valuedouble : 6.0f;
            s = std::min(std::max(s, 0.5f), 20.0f);
            g_sim_hold_start_ms = now_ms;
            g_sim_hold_until_ms = now_ms + (uint32_t)(s * 1000.0f);
        } else if (strcmp(cmd, "shake") == 0) {
            g_evt_shake = g_evt_shake + 1;
        } else if (strcmp(cmd, "pickup") == 0) {
            g_evt_pickup = g_evt_pickup + 1;
        } else if (strcmp(cmd, "putdown") == 0) {
            g_evt_putdown = g_evt_putdown + 1;
        } else {
            known = false;
        }
        ESP_LOGI(TAG, "message grok=%s%s", cmd, known ? "" : " (unknown)");
    }
    cJSON_Delete(root);
}

// Core 0 background I/O task: keeps all slow I2C (FT6336, Si12T, BMI270, AXP2101, PY32 RGB) off the render critical path!
static void grok_io_task(void *arg) {
    (void)arg;
    while (!g_hw_ready) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    g_hw.init_imu();
    uint32_t last_contact_ms = 0;
    int msg_div = 0;
    while (true) {
        grok::TouchSample touch = {};
        uint8_t bat = g_battery_pct;
        g_hw.poll_sensors(touch, bat);
        const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
        g_touch_screen = touch.screen_touched;
        g_touch_x = touch.screen_x;
        g_touch_y = touch.screen_y;
        g_battery_pct = bat;

        // Head strip gestures
        memcpy(g_last_pads, touch.head_pads, sizeof(g_last_pads));
        g_head.update(touch.head_pads, now_ms);
        const bool sim_hold = (int32_t)(g_sim_hold_until_ms - now_ms) > 0;
        g_touch_head = g_head.touched() || sim_hold;
        g_head_hold_s = sim_hold ? (float)(now_ms - g_sim_hold_start_ms) / 1000.0f : g_head.hold_s(now_ms);
        const int swipe = g_head.take_swipe();
        if (swipe != 0) {
            const bool with_grain = swipe * kGrainSign > 0;
            if (with_grain) g_evt_stroke_with = g_evt_stroke_with + 1;
            else g_evt_stroke_against = g_evt_stroke_against + 1;
            ESP_LOGI(TAG, "head stroke toward pad %d (%s)", swipe > 0 ? 2 : 0,
                     with_grain ? "with the grain" : "against the grain");
        }
        if (g_head.take_tap()) {
            g_evt_tap = g_evt_tap + 1;
            ESP_LOGI(TAG, "head tap");
        }

        // Shake / pick-up / put-down
        if (touch.accel_ok) {
            if (touch.screen_touched || g_head.touched()) last_contact_ms = now_ms;
            const bool suppress = (now_ms - last_contact_ms) < 400;
            const bool servo_moving = (int32_t)(now_ms - g_hw.last_servo_move_ms()) < 500;
            g_motion.update(touch.ax, touch.ay, touch.az, now_ms, suppress, servo_moving);
            if (g_motion.take_shake()) {
                g_evt_shake = g_evt_shake + 1;
                ESP_LOGI(TAG, "shake");
            }
            if (g_motion.take_pickup()) {
                g_evt_pickup = g_evt_pickup + 1;
                ESP_LOGI(TAG, "picked up (dmag=%.2fg tilt=%.0fdeg)", (double)g_motion.last_pickup_dmag(),
                         (double)g_motion.last_pickup_tilt());
            }
            if (g_motion.take_putdown()) {
                g_evt_putdown = g_evt_putdown + 1;
                ESP_LOGI(TAG, "put down");
            }
        }

        if (++msg_div >= 8) {  // ~5 Hz
            msg_div = 0;
            poll_messages(now_ms);
        }

        if (touch.power_long_press || g_req_poweroff) {
            g_req_poweroff = false;
            g_hw.power_off();
        } else if (touch.power_short_press) {
            g_pwr_short_evt = true;
        }

        g_hw.set_rgb_all(g_target_rgb_r, g_target_rgb_g, g_target_rgb_b);
        vTaskDelay(pdMS_TO_TICKS(25)); // 40 Hz touch/sensor polling
    }
}

struct StripeRenderCtx {
    grok::GrokFaceEngine *engine;
    int64_t cpu_us_accum;
};

static void render_stripe_cb(uint16_t *dst, int x0, int y0, int w, int rows, void *p) {
    auto *ctx = static_cast<StripeRenderCtx *>(p);
    int64_t t0 = esp_timer_get_time();
    ctx->engine->render_stripe(dst, x0, y0, w, rows);
    ctx->cpu_us_accum += (esp_timer_get_time() - t0);
}

static void grok_render_task(void *arg) {
    (void)arg;
    g_hw.init();
    g_hw_ready = true;
    g_ble.init();

    ESP_LOGI(TAG, "StackChan Grok Face high-FPS pipelined engine running (320x240, BLE '%s')", grok_ble::kDeviceName);

    int64_t prev_us = esp_timer_get_time();
    int64_t last_status_us = 0;
    int64_t last_servo_us = 0;
    uint8_t last_sent_expr = 0xFF;
    uint32_t seen_with = 0, seen_against = 0, seen_tap = 0, seen_shake = 0, seen_pickup = 0, seen_putdown = 0;

    int64_t stat_window_us = prev_us;
    int stat_frames = 0;
    int64_t stat_cpu_us = 0;
    bool logged_initial_fps = false;

    while (true) {
        int64_t now_us = esp_timer_get_time();
        float dt = (float)(now_us - prev_us) / 1000000.0f;
        prev_us = now_us;
        if (dt < 0.001f) dt = 0.001f;
        if (dt > 0.05f)  dt = 0.05f;

        // 1. Read latest touch/head sensors from Core 0 (zero I2C stall!)
        grok::ControlInput in = {};
        in.ble_connected = g_ble.is_connected();
        in.head_touched = g_touch_head;
        in.screen_touched = g_touch_screen;
        in.screen_touch_x = g_touch_x;
        in.screen_touch_y = g_touch_y;
        in.head_hold_s = g_head_hold_s;
        auto take = [](volatile uint32_t &counter, uint32_t &seen) {
            uint32_t c = counter;
            if (c == seen) return false;
            seen = c;
            return true;
        };
        if (take(g_evt_stroke_with, seen_with)) in.head_stroke = 1;
        if (take(g_evt_stroke_against, seen_against)) in.head_stroke = -1;
        in.head_tap = take(g_evt_tap, seen_tap);
        in.shaken = take(g_evt_shake, seen_shake);
        in.picked_up = take(g_evt_pickup, seen_pickup);
        in.put_down = take(g_evt_putdown, seen_putdown);

        // 2. Poll BLE joystick packets
        grok_ble::CtrlPacket pkt = {};
        bool new_action = false;
        if (g_ble.get_latest_ctrl(pkt, new_action)) {
            in.pan_x = (float)pkt.pan_x / 100.0f;
            in.tilt_y = (float)pkt.tilt_y / 100.0f;
            in.gaze_x = (float)pkt.gaze_x / 100.0f;
            in.gaze_y = (float)pkt.gaze_y / 100.0f;
            in.wink_left = (pkt.buttons & grok_ble::BTN_WINK_LEFT) != 0;
            in.wink_right = (pkt.buttons & grok_ble::BTN_WINK_RIGHT) != 0;
            in.manual_mode = (pkt.buttons & grok_ble::BTN_MANUAL_MODE) != 0;
            g_engine.set_manual_mode(in.manual_mode);

            if (new_action) {
                if (pkt.expr_cmd < grok_ble::EXPR_COUNT) {
                    g_engine.set_expression(static_cast<grok_ble::ExpressionId>(pkt.expr_cmd));
                }
                switch (pkt.action_cmd) {
                    case grok_ble::ACT_BLINK:         g_engine.trigger_blink(); break;
                    case grok_ble::ACT_NOD:           g_engine.trigger_nod(); break;
                    case grok_ble::ACT_BOUNCE_WIGGLE: g_engine.trigger_bounce_wiggle(); break;
                    case grok_ble::ACT_CENTER_HOME:   g_engine.trigger_center_home(); break;
                    case grok_ble::ACT_EXPR_PREV:     g_engine.prev_expression(); break;
                    case grok_ble::ACT_EXPR_NEXT:     g_engine.next_expression(); break;
                    default: break;
                }
            }
        }

        // 3. Apply any Power-key short press or EspHub CLI requests
        if (g_pwr_short_evt) {
            g_pwr_short_evt = false;
            if (g_engine.expression() == grok_ble::EXPR_SLEEPING) {
                g_engine.set_expression(grok_ble::EXPR_IDLE);
                g_engine.trigger_blink();
            } else {
                g_engine.set_expression(grok_ble::EXPR_SLEEPING);
            }
        }
        int ce = g_cli_expr;
        if (ce >= 0) {
            g_cli_expr = -1;
            g_engine.set_expression(static_cast<grok_ble::ExpressionId>(ce));
        }
        int ca = g_cli_action;
        if (ca != 0) {
            g_cli_action = 0;
            switch (ca) {
                case grok_ble::ACT_BLINK:         g_engine.trigger_blink(); break;
                case grok_ble::ACT_NOD:           g_engine.trigger_nod(); break;
                case grok_ble::ACT_BOUNCE_WIGGLE: g_engine.trigger_bounce_wiggle(); break;
                case grok_ble::ACT_CENTER_HOME:   g_engine.trigger_center_home(); break;
                case grok_ble::ACT_EXPR_PREV:     g_engine.prev_expression(); break;
                case grok_ble::ACT_EXPR_NEXT:     g_engine.next_expression(); break;
                default: break;
            }
        }

        // 4. Step physics + plan frame + pipelined dirty-rect internal-DMA stripe render (overlapped with SPI DMA!)
        int64_t t_cpu0 = esp_timer_get_time();
        g_engine.update(in, dt);
        grok::Rect dirty = g_engine.prepare_frame(true, in.ble_connected, eh_connected());
        int64_t prep_us = esp_timer_get_time() - t_cpu0;

        StripeRenderCtx rctx{&g_engine, prep_us};
        g_hw.flush_rect_pipelined(dirty.x0, dirty.y0, dirty.x1, dirty.y1, render_stripe_cb, &rctx);

        g_dirty_w = dirty.x1 - dirty.x0;
        g_dirty_h = dirty.y1 - dirty.y0;
        stat_cpu_us += rctx.cpu_us_accum;
        stat_frames++;

        // 5. Update servos at 50 Hz (non-blocking UART TX FIFO) & publish RGB target to Core 0
        grok::ServoCommand sv = g_engine.servo_target();
        if (now_us - last_servo_us >= 20000LL) {
            last_servo_us = now_us;
            g_hw.set_servos(sv.yaw_deg, sv.pitch_deg, 24);
        }

        grok::RgbColor rgb = g_engine.ambient_rgb();
        g_target_rgb_r = rgb.r;
        g_target_rgb_g = rgb.g;
        g_target_rgb_b = rgb.b;

        // 6. Notify BLE status back to AtomS3R Joystick on expr change or every 400ms
        uint8_t cur_expr = (uint8_t)g_engine.expression();
        if (in.ble_connected && (cur_expr != last_sent_expr || (now_us - last_status_us) >= 400000LL)) {
            last_sent_expr = cur_expr;
            last_status_us = now_us;
            grok_ble::StatusPacket st = {};
            st.expr_id = cur_expr;
            st.flags = (g_engine.manual_mode() ? 1u : 0u) |
                       (eh_connected() ? 2u : 0u) |
                       (in.head_touched ? 4u : 0u);
            st.yaw_deg = (int8_t)lroundf(sv.yaw_deg);
            st.pitch_deg = (int8_t)lroundf(sv.pitch_deg);
            st.battery_pct = g_battery_pct;
            g_ble.notify_status(st);
        }

        // 7. Rolling 1-second FPS telemetry
        int64_t end_us = esp_timer_get_time();
        if (end_us - stat_window_us >= 1000000LL) {
            float win_s = (float)(end_us - stat_window_us) / 1000000.0f;
            g_fps = (float)stat_frames / win_s;
            g_frame_ms = (win_s * 1000.0f) / (float)stat_frames;
            g_cpu_ms = ((float)stat_cpu_us / 1000.0f) / (float)stat_frames;
            if (!logged_initial_fps) {
                logged_initial_fps = true;
                ESP_LOGI(TAG, "Perf: %.1f FPS (frame=%.1fms, cpu=%.1fms, dirty=%dx%d) internal RAM free=%uK largest=%uK",
                         g_fps, g_frame_ms, g_cpu_ms, g_dirty_w, g_dirty_h,
                         (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024),
                         (unsigned)(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL) / 1024));
            }
            stat_window_us = end_us;
            stat_frames = 0;
            stat_cpu_us = 0;
        }

        // Keep IDLE1 fed if dirty rect was unusually tiny; otherwise SPI DMA semaphore already yields Core 1!
        if ((end_us - now_us) < 4000LL) {
            vTaskDelay(1);
        }
    }
}

}  // namespace

extern "C" void grok_face_start(void) {
    eh_cmd_register("grok", "Control Grok Face (status|next|prev|blink|nod|wiggle|home|<expr>|bootloader)", cmd_grok);
    xTaskCreatePinnedToCore(grok_io_task, "grok_io", 5120, nullptr, 3, nullptr, 0);
    xTaskCreatePinnedToCore(grok_render_task, "grok_face", 12288, nullptr, 5, nullptr, 1);
}
