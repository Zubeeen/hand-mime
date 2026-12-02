# Hand Mime

A Hiwonder uHand robot hand that copies my hand in real time. A webcam on my laptop (or on a Jetson Orin Nano) tracks my fingers with MediaPipe. A Python script turns each finger's bend into a 0–100 % value and sends it over USB to an Adafruit Feather STM32F405. The firmware on the Feather drives the five finger servos. It also uses an INA219 current sensor to tell when the hand is gripping something and stop squeezing.

```
Webcam → Python (MediaPipe → finger curl %) → USB CDC serial → STM32F405 firmware → PWM → 5 servos
                                                                   ↑
                                                     INA219 current sensor (I2C)
```

## Hardware

| Part | Role |
|---|---|
| Hiwonder uHand (5 × LFD-01 servos, 4.8–6 V) | The hand |
| Adafruit Feather STM32F405 Express | Controller (168 MHz Cortex-M4F) |
| Adafruit INA219 FeatherWing | High-side servo current sensing |
| Korad KD3005D bench supply | Servo power (≈5.5–5.8 V, 2.5 A limit) |
| 1000 µF electrolytic | Bulk capacitor across the servo rails |

The servos never draw power from the Feather. The Feather runs off USB from the laptop, and all grounds are tied together.

### Pin map

| Finger | Feather pin | STM32 pin | Timer |
|---|---|---|---|
| Thumb | 5 | PC7 | TIM3_CH2 |
| Index | 6 | PC6 | TIM3_CH1 |
| Middle | 9 | PB8 | TIM4_CH3 |
| Ring | 10 | PB9 | TIM4_CH4 |
| Pinky | SCK | PB13 | TIM1_CH1N |
| INA219 | SDA / SCL | PB7 / PB6 | I2C1 @ 400 kHz |
| Status LED | 13 | PC1 | GPIO |

Servo PWM runs at 50 Hz with 1 µs resolution. TIM3 and TIM4 use PSC 83 and TIM1 uses PSC 167, all with ARR 19999, so CCR equals the pulse width in µs. The pinky is on a complementary TIM1 output, so it starts with `HAL_TIMEx_PWMN_Start()`.

Power path: supply + → INA219 Vin+ → Vin− → servo + rail; supply − → servo − rail → Feather GND.

## Firmware (`firmware/`)

STM32CubeIDE project. The configuration lives in `handmime_blink.ioc`. My code is in `Core/Src/main.c` and the RX hook in `USB_DEVICE/App/usbd_cdc_if.c`.

- **Servo control.** Each finger has a target from 0 % (open) to 100 % (closed), mapped through a per-finger calibration table (`CAL_OPEN` / `CAL_CLOSED`, in µs; the thumb runs in reverse). A 20 ms control tick moves each servo at most 150 µs toward its target, which smooths jumpy tracking data.
- **PC link.** The USB CDC receive callback (an interrupt) puts each byte into the FreeRTOS queue `rxQueue` with a zero timeout. `commsTask` blocks on that queue and runs the bytes through a state-machine parser. If no valid packet arrives for 500 ms, the firmware reports "link lost" and holds position.
- **Current sensing.** The INA219 sits at 0x40 with CONFIG 0x1DDF and CALIB 4096, giving 0.1 mA/bit. It is read every 50 ms.
- **Grip detection.** When the fingers have settled and the current stays more than 150 mA above the learned idle level for 100 ms, the firmware probes each finger that is at least 30 % closed. It backs that finger off 8 % and waits 300 ms. If the current drops by 40 mA or more, that finger was pushing on something, so its position is held there. A finger is released once its target opens more than 10 % past the hold point. Grip logic is skipped while the servo bus is below 4 V (supply off) and for 1.5 s after power-up.
- **FreeRTOS (CMSIS-RTOS v2).** The firmware runs as four tasks. SysTick belongs to the kernel, so the HAL timebase moved to TIM6.

| Task | Priority | Period | Job |
|---|---|---|---|
| `controlTask` | AboveNormal | 20 ms (`osDelayUntil`) | Servo smoothing and grip detection. Owns the grip state |
| `sensorTask` | Normal | 50 ms | INA219 reads over I2C |
| `commsTask` | Normal | on data | Starts USB, parses packets and keys, link-lost check, status LED |
| `statsTask` | BelowNormal | 1 s | Status printout |

All USB printing goes through `say()`, which takes `printMutex` (20 ms timeout) and skips output while the USB isn't enumerated. The `g` key only sets a request flag. `controlTask` performs the toggle, so grip state has a single writer.

### Packet format

```
0xAA 0x55 thumb index middle ring pinky checksum
```

Finger values range from 0 to 100. The checksum is the sum of the five finger bytes mod 256. Bytes that aren't part of a packet are treated as keyboard commands.

### Serial commands (115200, any terminal)

| Key | Action |
|---|---|
| `1`–`5` | Select a finger |
| `+` / `-` | Close / open the selected finger by 5 % |
| `o` / `c` | Open / close all fingers |
| `g` | Grip detection on/off |
| `v` | Stream current every 50 ms |

### Serial bridge mode (optional)

Setting `#define BRIDGE_MODE 1` in `main.c` turns the Feather into a USB-to-TTL adapter: USART3 on the TX/RX pins (PB10/PB11, 115200) is set up at the register level and bridged to USB CDC through interrupt-driven ring buffers. I wrote it to read a Jetson's serial console without a dedicated cable. It's off by default and hasn't been tested on hardware yet.

### Building and flashing

1. Open `handmime_blink.ioc` in STM32CubeMX and click **GENERATE CODE**. This recreates `Drivers/` and `Middlewares/` (HAL, USB device library and the FreeRTOS kernel), which aren't checked in.
2. Import the folder into STM32CubeIDE (File → Import → Existing Projects into Workspace) and build.
3. The Feather has no debugger, so flash it over USB DFU. Jumper **B0 to 3.3 V**, press Reset, and program `Debug/handmime_blink.elf` with STM32CubeProgrammer (USB). Then pull the jumper and press Reset again. If the red LED stays dark afterwards, the board is still in the bootloader.

## Host (`host/`)

```bash
python3 -m venv venv && source venv/bin/activate
pip install -r host/requirements.txt
python host/hand_mime.py             # webcam + robot hand
python host/hand_mime.py --no-serial # tracking only, no board
python host/wave_test.py             # scripted finger wave, no camera
python host/hand_mime.py --headless  # no window: video + calibration buttons at http://<ip>:8080
```

On Linux the camera opens through V4L2 (MJPG first, with an automatic fallback if the frames come back black) and the board is found as `/dev/hand-mime` or `/dev/ttyACM*`. A background thread keeps only the newest camera frame so the tracker never works on stale images. `--hands 2` looks for a second hand so it can't hide yours, at some speed cost.

`hand_mime.py` uses MediaPipe's HandLandmarker in VIDEO mode. Each finger's curl comes from its joint bend angles plus a fingertip distance term, smoothed with a One Euro filter. Only a hand inside the on-screen control box drives the robot. Calibration keys: `o` open, `c` closed, `a` auto-learn, `d` debug numbers, `r` reset. Learned calibration is saved next to the script. The script downloads the MediaPipe model on first run.

Only one program can hold the serial port at a time, so close any `screen` or `miniterm` session first.

## Jetson (`jetson/`)

The Jetson Orin Nano Super can replace the laptop: `bash jetson/setup_jetson.sh` installs everything, and a systemd unit can start the tracker at boot. See [`jetson/README.md`](jetson/README.md) for the full bring-up.

It works end to end, but the pip MediaPipe wheel runs on the Jetson's CPU only, so tracking reaches about **12 fps** versus a smoother run on my MacBook. Moving the hand model to the GPU with TensorRT is the next step.

## Lessons from bring-up

- The link timeout once compared against a stale `now`. The unsigned subtraction wrapped around and caused false "link lost" messages.
- Fully open, the fingers drew about 220 mA against the end stops, versus about 146 mA closed. Backing the open calibration off fixed it.
- When all five fingers move at once, the current peaks at 1.2–1.6 A and the bus sags to about 4.5–4.9 V. Short, thick power wires (and eventually a soldered board) are next.
- Moving the board to the Jetson, the servos went dead. The INA219 log said why: `bus: 3.30 V` meant a 3.3 V jumper was feeding the servo rail, and then `bus: ~1.2 V` at a steady 14 mA meant the Feather and the servo supply didn't share a ground, so the servos had power but couldn't read the PWM signal.
- A Jetson that drops into the UEFI `Shell>` with no SD card in the mapping table usually just has the card not clicked in.

## Next

- Find the finger still pushing at its open stop (open ≈ 205 mA vs closed ≈ 132 mA)
- Run the hand model on the Jetson's GPU (TensorRT) so it beats the laptop
- Measure end-to-end latency (camera → servo)
- Soldered perfboard servo board with screw terminals and proper power wiring
- Watchdog and stack-usage monitoring for the RTOS tasks
- Gripping demo (closing on a ball and holding)
