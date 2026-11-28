# awesome-m5stack-stackchan

EspHub projects and firmware examples for **M5Stack StackChan** (`m5stack/stackchan`).

## Supported Boards

| Board ID | Model | SoC | Flash | `m5_board_id` |
|---|---|---|---|---|
| `m5stack/stackchan` | M5Stack StackChan | `esp32s3` | 16 MB (Quad) | `27` |

## Projects

| Slug | Name | Boards | EspHub Project ID |
|---|---|---|---|
| `rgb-led` | StackChan RGB LED | `m5stack/stackchan` | `70adb659-8759-4b4c-b1ab-83ccf287163b` |

## Local Validation & Build

```bash
npm run validate
npm test
python3 scripts/build.py --all --out dist
```
