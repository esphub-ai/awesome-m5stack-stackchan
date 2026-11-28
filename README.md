# awesome-m5stack-stackchan

EspHub projects and firmware examples for **M5Stack StackChan** (`m5stack/stackchan`).

## Supported Boards

| Board ID | Model | SoC | Flash | PSRAM | `m5_board_id` |
|---|---|---|---|---|---|
| `m5stack/stackchan` | M5Stack StackChan | `esp32s3` | 16 MB (Quad) | Quad | `27` |

## Projects

| Slug | Name | Boards | EspHub Project ID |
|---|---|---|---|
| `xiaozhi` | Xiaozhi AI Assistant | `m5stack/stackchan` | `19430c22-5861-4369-9269-62e61e6401f8` |

## Local Validation & Build

```bash
npm run validate
npm test
python3 scripts/build.py --all --out dist
```
