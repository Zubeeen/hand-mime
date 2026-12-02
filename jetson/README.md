# Hand Mime on a Jetson Orin Nano Super

The Jetson replaces the laptop as the computer that runs `host/hand_mime.py`. The STM32 firmware doesn't change.

```
USB webcam → Jetson (MediaPipe) → USB → STM32 Feather → servos
```

| File | What it is |
|---|---|
| `setup_jetson.sh` | One-time setup: venv from `host/requirements.txt`, permissions, udev rule, systemd unit |
| `99-hand-mime.rules` | Names the Feather `/dev/hand-mime` (USB 0483:5740) |
| `hand-mime.service` | Runs `hand_mime.py --headless` at boot (installed by the script, not enabled) |

## Results so far

| | |
|---|---|
| Board | Jetson Orin Nano Super Developer Kit, JetPack 6.2.1 (L4T 36.4), firmware 36.4.3 |
| Camera | Logitech Brio 100, 640×480 |
| Vision rate | **≈12 fps** in MAXN_SUPER mode |
| End-to-end | Works: tracking → USB → STM32 → servos |

The pip `mediapipe` wheel runs on the **CPU only** on the Jetson. My MacBook is faster, so it's still the main demo machine. Running the hand model on the GPU with TensorRT is the next step.

## 1. Flash the microSD (on a Mac or PC)

1. Download the **JetPack 6.2.1 SD card image** for the Orin Nano Developer Kit: https://developer.nvidia.com/embedded/jetpack-sdk-621. JetPack 7.x dropped the SD image and needs a USB-stick installer instead.
2. Flash the `.zip` directly with balenaEtcher (https://etcher.balena.io) and let validation finish. Pick the zip itself: both the 6.2.1 and 5.1.3 zips contain a file called `sd-blob.img`, so it's easy to flash the wrong one.
3. A 64–128 GB microSD is fine (A1 works; A2 is a bit faster).
4. Insert the card on the **underside of the module**, contacts facing up, **until it clicks**. A card that isn't clicked in drops the board into the UEFI `Shell>` with no SD entry in the mapping table.

## 2. First boot

The easiest route is a DisplayPort monitor (or a DP→HDMI cable) plus a USB keyboard, for about 15 minutes. The Jetson's USB-C port does **not** carry video.

- If it lands at `Shell>`, type `exit`. The setup menu shows the firmware version at the top, and **36.x is required for JetPack 6**. With older firmware, use JetPack 5.1.3 as a bridge first: https://docs.nvidia.com/jetson/orin-nano-devkit/user-guide/latest/update_firmware.html
- In the setup wizard, keep the APP partition at the maximum and pick a Wi-Fi without a sign-in page (a phone hotspot works). Captive portals break apt and pip with `Clearsigned file isn't valid` or SSL certificate errors.

## 3. Connect from the Mac over USB-C (no Wi-Fi needed)

Plug the Jetson's USB-C port into the Mac:

```bash
ssh <user>@192.168.55.1
```

- `kex_exchange_identification: Connection reset` right after boot means sshd isn't up yet. Wait a minute.
- A serial console also shows up as `/dev/cu.usbmodem…` (`screen /dev/cu.usbmodemXXXX 115200`).
- The Jetson has no clock battery. If downloads fail with certificate errors, check `date` and run `sudo timedatectl set-ntp true`.

## 4. Install

```bash
git clone https://github.com/Zubeeen/hand-mime.git
cd hand-mime
bash jetson/setup_jetson.sh
sudo reboot            # so the dialout/video groups apply
```

Full power mode (stays set across reboots):

```bash
grep POWER_MODEL /etc/nvpmodel.conf   # MAXN_SUPER is ID 2 on the Orin Nano Super
sudo nvpmodel -m 2
sudo jetson_clocks                     # resets on reboot
```

## 5. Run

```bash
ls /dev/video* /dev/hand-mime                                          # both should exist
jetson/venv/bin/python host/hand_mime.py --headless --no-serial        # camera only
jetson/venv/bin/python host/hand_mime.py --headless                    # with the robot
```

Open **http://192.168.55.1:8080** on the Mac to see the annotated video and the calibration buttons. In Chrome on macOS, allow **System Settings → Privacy & Security → Local Network → Google Chrome**, or the page shows `ERR_ADDRESS_UNREACHABLE` even though `curl` works.

Copying a Mac calibration over is optional:

```bash
scp host/calibration_v2.json <user>@192.168.55.1:~/hand-mime/host/
```

Autostart once it works:

```bash
sudo systemctl enable --now hand-mime
journalctl -u hand-mime -f
```

Stop the service before running anything else that uses the serial port.

## Troubleshooting

| Symptom | Cause / fix |
|---|---|
| `Shell>` at boot, no SD in the mapping table | Card not clicked in, or the wrong image on it |
| `ping 192.168.55.1` fails | Jetson still booting, or the USB-C cable is loose. Replug the cable at the Mac end |
| Black video in the browser | Check the lens shutter (the Brio 100 has one). The script also falls back from MJPG automatically |
| `bus: 0.00 V` in the STM32 log | Servo supply off or not reaching Vin+ |
| `bus: 3.30 V`, servos dead | Something is feeding 3.3 V onto the servo rail. Only Vin− and the servo red wires belong there |
| `bus: ~1.2 V`, steady ~14 mA, servos ignore commands | **No common ground.** Connect Feather GND to the same rail as the supply − and the servo grounds |
| `Resource busy` on the serial port | The service (or another terminal) holds the port |
| Low fps that doesn't change with code tweaks | The camera may drop to ~12–15 fps in dim light. Add light or set `exposure_dynamic_framerate=0` with `v4l2-ctl` |
