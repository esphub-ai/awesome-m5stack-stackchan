# awesome-m5stack-stackchan

EspHub projects and firmware examples for **M5Stack StackChan** (`m5stack/stackchan`).

## On EspHub

[EspHub](https://esphub.ai) gives coding agents such as Claude Code, Codex, and Cursor MCP tools to build, wirelessly OTA-flash, roll back, and remotely access ESP32 boards. The projects in this repository are published to the EspHub catalog and can be installed over the air.

- **Board pages:** [M5Stack StackChan](https://esphub.ai/boards/m5stack/stackchan)
- **Project pages:** [Grok Bot Animated Face](https://esphub.ai/projects/grok-bot-animated-face) · [StackChan Factory Firmware](https://esphub.ai/projects/stackchan-factory-firmware) · [OpenAI Live Voice Assistant](https://esphub.ai/projects/openai-live-voice-assistant) · [Xiaozhi AI Voice Assistant](https://esphub.ai/projects/xiaozhi-ai-voice-assistant)
- **Compare:** [ESP32-S3 boards with display](https://esphub.ai/boards/best/esp32-s3-display) · [ESP32 boards for voice & AI assistants](https://esphub.ai/boards/best/esp32-voice-ai) · [ESP32 camera boards](https://esphub.ai/boards/best/esp32-camera) · [Battery-powered ESP32 boards](https://esphub.ai/boards/best/esp32-battery)
- **Browse:** [All M5Stack boards](https://esphub.ai/boards/m5stack) · [All ESP32 boards](https://esphub.ai/boards) · [All projects](https://esphub.ai/projects)

## Supported Boards

| Board ID | Model | SoC | Flash | PSRAM | `m5_board_id` |
|---|---|---|---|---|---|
| `m5stack/stackchan` | M5Stack StackChan | `esp32s3` | 16 MB (Quad) | Quad | `27` |

## Projects (4)

| Slug | Name | Boards | EspHub Project ID |
|---|---|---|---|
| `grok-face` | Grok Bot Animated Face | `m5stack/stackchan` | `f4ab1d14-1f64-4662-8a9b-007bd0470c91` |
| `openai-live` | OpenAI Live Voice Assistant | `m5stack/stackchan` | `4bba8893-f4e9-4dbc-8df8-7314de92c111` |
| `stackchan-factory-demo` | StackChan Factory Firmware | `m5stack/stackchan` | `b0b6c545-4fde-46ff-9581-26d90eec5d39` |
| `xiaozhi` | Xiaozhi AI Assistant | `m5stack/stackchan` | `a75642a4-3cf4-4cd9-aace-cf740ed79418` |

## Local Validation & Build

```bash
npm run validate
npm test
python3 scripts/build.py --all --out dist
```

## Return to EspHub Bootloader

For an in-app **Return to EspHub Bootloader** action, include `eh_agent.h` and call `eh_enter_bootloader()` after `eh_agent_start()` succeeds. The device restarts on success. If the call returns an error, report it in the application.
