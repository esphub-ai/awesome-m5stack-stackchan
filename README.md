# awesome-m5stack-stackchan

EspHub projects and firmware examples for **M5Stack StackChan** (`m5stack/stackchan`).

## Supported Boards

| Board ID | Model | SoC | Flash | PSRAM | `m5_board_id` |
|---|---|---|---|---|---|
| `m5stack/stackchan` | M5Stack StackChan | `esp32s3` | 16 MB (Quad) | Quad | `27` |

## Projects (3)

| Slug | Name | Boards | EspHub Project ID |
|---|---|---|---|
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
