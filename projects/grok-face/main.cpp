// SPDX-License-Identifier: MIT
#include "eh_agent.h"
#include "grok_app.hpp"

extern "C" void app_main(void) {
    ESP_ERROR_CHECK(eh_agent_start());
    ESP_ERROR_CHECK(eh_manage_wifi());
    grok_face_start();
}
