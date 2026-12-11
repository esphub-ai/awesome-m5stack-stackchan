# Grok Bot Animated Face

High-FPS animated Grok Bot avatar firmware for **M5Stack StackChan**. It is built with the **EspHub SDK** and pairs with the AtomS3R BLE Joystick Remote ([`stackchan-ble-remote`](https://github.com/esphub-ai/awesome-m5stack-atom/tree/main/projects/stackchan-ble-remote)).

The face reacts to touch and motion without ever moving the neck. The servos only move when the joystick drives them, or for explicit nod / tumble / home actions.

## Hardware
- **Board**: `m5stack/stackchan` (ESP32-S3, 16 MB flash, 8 MB PSRAM)
- **Display**: ILI9342 320×240 on `SPI3` (`MOSI=GPIO37`, `SCLK=GPIO36`, `CS=GPIO3`, `DC=GPIO35`), pipelined dirty-rect rendering from internal DMA stripes
- **I2C bus** `I2C_NUM_1` (`SDA=GPIO12`, `SCL=GPIO11`):
  - AXP2101 PMIC `0x34`
  - AW9523 IO expander `0x58`
  - FT6336 touchscreen `0x38`
  - Si12T 3-pad head touch strip `0x68`
  - PY32 IO expander (12 RGB LEDs) `0x6F`
  - BMI270 IMU `0x69`
- **Neck servos**: Feetech SCSCL pan/tilt on `UART1` (`TX=GPIO6`, `RX=GPIO7`, 1 Mbps)

## Touch and Motion
| Gesture | Reaction |
|---|---|
| Pat the head (short touch) | Happy bounce; wakes the face up |
| Stroke the head front to back (with the grain) | Content: `^^` eyes, blush and floating hearts (~2.8 s) |
| Stroke the head back to front (against the grain) | Grumpy: glare and anger mark (~2.4 s) |
| Rest a hand on the head | Gets drowsy after ~1.2 s and falls asleep after ~4.5 s |
| Shake it (3 strong jolts in quick succession) | Dizzy spiral eyes (~3 s) |
| Pick it up | Startled look (~1.9 s) |
| Put it down (still for 2 s) | Relieved blink |
| Tap the screen | Bounce, blink and sparkles; wakes the face up |
| Hold a finger on the screen | Eyes follow the finger |
| Power key, short press | Toggle sleep |
| Power key, hold 1 s | Graceful power-off |

## Joystick Remote
| Control | Action |
|---|---|
| Left stick | Pan / tilt the neck servos |
| Right stick | Move the gaze (no servo motion) |
| L / R short press | Previous / next expression |
| L / R hold | Left / right protective wink |
| Left stick click | Nod and morph to the next body shape |
| Right stick click | 3D head-over-heels tumble |
| Screen button, short press | Next color theme, blink and center the neck |
| Screen button, hold 0.6 s | Toggle Auto / Manual (Manual stops the autonomous glances) |

The face has 9 expressions: Idle, Happy, Working, Thinking, Celebrate, Surprised, Alert, Notify and Sleeping.

## EspHub CLI (`grok`)
- `grok` or `grok status`: show the expression, mood, shape, theme, manual mode, BLE connection and servo angles
- `grok next` / `grok prev`: next / previous expression
- `grok <expression>`: jump to an expression, for example `grok happy`
- `grok blink`: blink
- `grok nod`: nod and morph to the next shape
- `grok wiggle`: run the tumble
- `grok home`: switch to the next theme and home the neck
- `grok poweroff`: power off
- `grok bootloader`: enter the EspHub Bootloader

## Notes
- StackChan has no boot key. If an app never reaches EspHub, it can only be recovered over USB.
- mbedTLS and Wi-Fi/LwIP buffers live in PSRAM (`sdkconfig.defaults`). This leaves enough internal RAM for the renderer and still completes the EspHub TLS handshake.
