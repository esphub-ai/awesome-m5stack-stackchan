#pragma once

#include <cstdint>
#include "ble_proto.hpp"

namespace grok {

class GrokBlePeripheral {
public:
    void init();
    bool is_connected() const;

    // Fetch latest control packet and whether a fresh packet arrived since last read.
    // Returns false if disconnected or timed out (>600 ms without packet).
    bool get_latest_ctrl(grok_ble::CtrlPacket &out, bool &new_action);

    void notify_status(const grok_ble::StatusPacket &status);
};

}  // namespace grok
