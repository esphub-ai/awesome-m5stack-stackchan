#include "grok_ble.hpp"

#include <cstring>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

namespace grok {

static const char *TAG = "GROK_BLE";

namespace {

static SemaphoreHandle_t s_mtx = nullptr;
static uint16_t s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
static uint16_t s_status_val_handle = 0;
static bool s_notify_enabled = false;
static uint8_t s_own_addr_type = BLE_OWN_ADDR_PUBLIC;

static grok_ble::CtrlPacket s_latest_ctrl = {};
static grok_ble::StatusPacket s_latest_status = {};
static bool s_has_ctrl = false;
static int64_t s_last_ctrl_us = 0;
static uint8_t s_last_consumed_action_seq = 0;

static ble_uuid128_t s_svc_uuid = BLE_UUID128_INIT(
    0x10, 0x8d, 0x0f, 0xc2, 0x74, 0x5b, 0x1e, 0x9a,
    0x92, 0x4f, 0x3b, 0x7c, 0x01, 0x00, 0xe5, 0xa8);
static ble_uuid128_t s_ctrl_uuid = BLE_UUID128_INIT(
    0x10, 0x8d, 0x0f, 0xc2, 0x74, 0x5b, 0x1e, 0x9a,
    0x92, 0x4f, 0x3b, 0x7c, 0x02, 0x00, 0xe5, 0xa8);
static ble_uuid128_t s_status_uuid = BLE_UUID128_INIT(
    0x10, 0x8d, 0x0f, 0xc2, 0x74, 0x5b, 0x1e, 0x9a,
    0x92, 0x4f, 0x3b, 0x7c, 0x03, 0x00, 0xe5, 0xa8);

static void start_advertising();

static int gatt_access_cb(uint16_t conn_handle, uint16_t attr_handle,
                          struct ble_gatt_access_ctxt *ctxt, void *arg) {
    (void)conn_handle;
    (void)attr_handle;
    (void)arg;

    if (ble_uuid_cmp(ctxt->chr->uuid, &s_ctrl_uuid.u) == 0) {
        if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
            grok_ble::CtrlPacket pkt = {};
            uint16_t copied = 0;
            int rc = ble_hs_mbuf_to_flat(ctxt->om, &pkt, sizeof(pkt), &copied);
            if (rc == 0 && copied == sizeof(pkt) && grok_ble::validate_ctrl(pkt)) {
                if (s_mtx && xSemaphoreTake(s_mtx, pdMS_TO_TICKS(5)) == pdTRUE) {
                    s_latest_ctrl = pkt;
                    s_has_ctrl = true;
                    s_last_ctrl_us = esp_timer_get_time();
                    xSemaphoreGive(s_mtx);
                }
            }
            return 0;
        }
        return BLE_ATT_ERR_UNLIKELY;
    }

    if (ble_uuid_cmp(ctxt->chr->uuid, &s_status_uuid.u) == 0) {
        if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
            grok_ble::StatusPacket st = {};
            if (s_mtx && xSemaphoreTake(s_mtx, pdMS_TO_TICKS(5)) == pdTRUE) {
                st = s_latest_status;
                xSemaphoreGive(s_mtx);
            }
            int rc = os_mbuf_append(ctxt->om, &st, sizeof(st));
            return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        return BLE_ATT_ERR_UNLIKELY;
    }

    return BLE_ATT_ERR_UNLIKELY;
}

static const struct ble_gatt_chr_def s_gatt_chrs[] = {
    {
        .uuid = &s_ctrl_uuid.u,
        .access_cb = gatt_access_cb,
        .arg = nullptr,
        .descriptors = nullptr,
        .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
        .min_key_size = 0,
        .val_handle = nullptr,
        .cpfd = nullptr,
    },
    {
        .uuid = &s_status_uuid.u,
        .access_cb = gatt_access_cb,
        .arg = nullptr,
        .descriptors = nullptr,
        .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
        .min_key_size = 0,
        .val_handle = &s_status_val_handle,
        .cpfd = nullptr,
    },
    {
        .uuid = nullptr,
        .access_cb = nullptr,
        .arg = nullptr,
        .descriptors = nullptr,
        .flags = 0,
        .min_key_size = 0,
        .val_handle = nullptr,
        .cpfd = nullptr,
    },
};

static const struct ble_gatt_svc_def s_gatt_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &s_svc_uuid.u,
        .includes = nullptr,
        .characteristics = s_gatt_chrs,
    },
    {
        .type = 0,
        .uuid = nullptr,
        .includes = nullptr,
        .characteristics = nullptr,
    },
};

static int gap_event_cb(struct ble_gap_event *event, void *arg) {
    (void)arg;
    switch (event->type) {
        case BLE_GAP_EVENT_CONNECT:
            if (event->connect.status == 0) {
                s_conn_handle = event->connect.conn_handle;
                s_notify_enabled = false;
                ESP_LOGI(TAG, "BLE joystick connected (handle=%u)", s_conn_handle);
                // Request low-latency connection interval (15-30ms)
                struct ble_gap_upd_params params = {};
                params.itvl_min = 12;  // 15ms
                params.itvl_max = 24;  // 30ms
                params.latency = 0;
                params.supervision_timeout = 300;  // 3s
                ble_gap_update_params(s_conn_handle, &params);
            } else {
                ESP_LOGW(TAG, "BLE connect failed status=%d; restarting adv", event->connect.status);
                start_advertising();
            }
            return 0;

        case BLE_GAP_EVENT_DISCONNECT:
            ESP_LOGI(TAG, "BLE joystick disconnected (reason=%d)", event->disconnect.reason);
            s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
            s_notify_enabled = false;
            if (s_mtx && xSemaphoreTake(s_mtx, pdMS_TO_TICKS(5)) == pdTRUE) {
                s_has_ctrl = false;
                xSemaphoreGive(s_mtx);
            }
            start_advertising();
            return 0;

        case BLE_GAP_EVENT_SUBSCRIBE:
            if (event->subscribe.attr_handle == s_status_val_handle) {
                s_notify_enabled = (event->subscribe.cur_notify != 0);
                ESP_LOGI(TAG, "BLE status notify=%d", s_notify_enabled);
            }
            return 0;

        case BLE_GAP_EVENT_ADV_COMPLETE:
            start_advertising();
            return 0;

        default:
            return 0;
    }
}

static void start_advertising() {
    struct ble_hs_adv_fields fields = {};
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.name = reinterpret_cast<const uint8_t *>(grok_ble::kDeviceName);
    fields.name_len = (uint8_t)strlen(grok_ble::kDeviceName);
    fields.name_is_complete = 1;
    ble_gap_adv_set_fields(&fields);

    struct ble_hs_adv_fields rsp_fields = {};
    rsp_fields.uuids128 = &s_svc_uuid;
    rsp_fields.num_uuids128 = 1;
    rsp_fields.uuids128_is_complete = 1;
    ble_gap_adv_rsp_set_fields(&rsp_fields);

    struct ble_gap_adv_params adv_params = {};
    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    adv_params.itvl_min = 48;   // 30ms
    adv_params.itvl_max = 96;   // 60ms

    int rc = ble_gap_adv_start(s_own_addr_type, nullptr, BLE_HS_FOREVER, &adv_params, gap_event_cb, nullptr);
    if (rc != 0 && rc != BLE_HS_EALREADY) {
        ESP_LOGW(TAG, "ble_gap_adv_start rc=%d", rc);
    } else {
        ESP_LOGI(TAG, "Advertising BLE as '%s'", grok_ble::kDeviceName);
    }
}

static void ble_on_reset(int reason) {
    ESP_LOGW(TAG, "NimBLE reset reason=%d", reason);
}

static void ble_on_sync() {
    int rc = ble_hs_util_ensure_addr(0);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_hs_util_ensure_addr rc=%d", rc);
        return;
    }
    rc = ble_hs_id_infer_auto(0, &s_own_addr_type);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_hs_id_infer_auto rc=%d", rc);
        return;
    }
    start_advertising();
}

static void nimble_host_task(void *param) {
    (void)param;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

}  // namespace

void GrokBlePeripheral::init() {
    s_mtx = xSemaphoreCreateMutex();
    grok_ble::finalize_status(s_latest_status);

    esp_err_t err = nimble_port_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nimble_port_init failed: %s", esp_err_to_name(err));
        return;
    }

    ble_hs_cfg.reset_cb = ble_on_reset;
    ble_hs_cfg.sync_cb = ble_on_sync;

    ble_svc_gap_init();
    ble_svc_gatt_init();
    ble_svc_gap_device_name_set(grok_ble::kDeviceName);

    int rc = ble_gatts_count_cfg(s_gatt_svcs);
    if (rc == 0) {
        rc = ble_gatts_add_svcs(s_gatt_svcs);
    }
    if (rc != 0) {
        ESP_LOGE(TAG, "GATT svc register rc=%d", rc);
        return;
    }

    nimble_port_freertos_init(nimble_host_task);
}

bool GrokBlePeripheral::is_connected() const {
    return s_conn_handle != BLE_HS_CONN_HANDLE_NONE;
}

bool GrokBlePeripheral::get_latest_ctrl(grok_ble::CtrlPacket &out, bool &new_action) {
    new_action = false;
    if (s_conn_handle == BLE_HS_CONN_HANDLE_NONE) return false;
    if (!s_mtx || xSemaphoreTake(s_mtx, pdMS_TO_TICKS(3)) != pdTRUE) return false;
    bool ok = s_has_ctrl && ((esp_timer_get_time() - s_last_ctrl_us) < 800000LL);
    if (ok) {
        out = s_latest_ctrl;
        if (out.action_seq != s_last_consumed_action_seq) {
            s_last_consumed_action_seq = out.action_seq;
            new_action = true;
        }
    }
    xSemaphoreGive(s_mtx);
    return ok;
}

void GrokBlePeripheral::notify_status(const grok_ble::StatusPacket &status) {
    grok_ble::StatusPacket st = status;
    grok_ble::finalize_status(st);
    if (s_mtx && xSemaphoreTake(s_mtx, pdMS_TO_TICKS(3)) == pdTRUE) {
        s_latest_status = st;
        xSemaphoreGive(s_mtx);
    }
    if (s_conn_handle == BLE_HS_CONN_HANDLE_NONE || !s_notify_enabled) return;
    struct os_mbuf *om = ble_hs_mbuf_from_flat(&st, sizeof(st));
    if (om) {
        ble_gatts_notify_custom(s_conn_handle, s_status_val_handle, om);
    }
}

}  // namespace grok
