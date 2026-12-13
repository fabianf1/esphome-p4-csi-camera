# ESPHome ESP32-P4 MIPI CSI Camera Component

> **Experimental, heavily vibe-coded project.** Treat every feature as a work in progress and validate it against your own board, ESPHome version, and use case.

An ESPHome external component that adds MIPI CSI camera support for ESP32-P4 boards with the OV02C10 sensor. This is a heavily extended fork of [sullb/esphome-p4-csi-camera](https://github.com/sullb/esphome-p4-csi-camera) — see **[Changes since the upstream version](#changes-since-the-upstream-version)** below for everything that is different.

## What Works

- ✅ OV02C10 sensor detection and initialization via `esp_video` (1920×1080 RGB565 via ISP)
- ✅ Hardware JPEG encoding (quality 10–100, runtime-adjustable)
- ✅ Streaming to Home Assistant via the ESPHome native API and web server
- ✅ **Auto white balance** — gray-world loop on the software WB gains, runtime switch, live gains mirrored to HA
- ✅ **Working AE target** — software auto exposure enforces the "Camera AE Target" number (2–200) with a highlight guard
- ✅ **Resolution scaling** — PPA hardware downscale to 75% / 50% / 25% at runtime (select entity)
- ✅ **Runtime max framerate** (0.5–10 fps number entity)
- ✅ Stable streaming alongside an MIPI-DSI/LVGL display (tested on the same board)
- ✅ Torn-frame-free delivery (rotating JPEG slots with reader leases)

## Hardware Support

- **SoC:** ESP32-P4 (tested on rev1.3 engineering sample)
- **Camera Sensor:** OV02C10 (2MP, 1920×1080 output via ISP)
- **Interface:** MIPI CSI-2 (2-lane)
- **Tested Board:** Guition JC8012P4A1C_I_W_Y (800×1280 panel), incl. coexistence with its MIPI-DSI display

## Quick Start

```yaml
substitutions:
  name: "p4-camera"
  friendly_name: "P4 Camera"

esphome:
  name: ${name}
  friendly_name: ${friendly_name}

esp32:
  variant: esp32p4
  flash_size: 16MB
  cpu_frequency: 360MHZ
  engineering_sample: true
  framework:
    type: esp-idf
    advanced:
      enable_idf_experimental_features: true
      # NO execute_from_psram: PSRAM-resident task stacks trip the
      # cache-disable assert on any flash write (NVS/preferences/WiFi).
      disable_vfs_support_termios: false
      disable_vfs_support_select: false
      disable_vfs_support_dir: false

logger:
  hardware_uart: USB_SERIAL_JTAG

psram:
  mode: hex
  speed: 200MHz

esp32_hosted:
  variant: esp32c6
  reset_pin: GPIO54
  cmd_pin: GPIO19
  clk_pin: GPIO18
  d0_pin: GPIO14
  d1_pin: GPIO15
  d2_pin: GPIO16
  d3_pin: GPIO17
  active_high: true

wifi:
  ssid: !secret wifi_ssid
  password: !secret wifi_password

api:

ota:
  - platform: esphome

external_components:
  - source:
      type: local
      path: components
    components: [p4_csi_camera]

p4_csi_camera:
  id: csi_cam
  name: "Panel Camera"
  resolution: 1928X1092
  data_lanes: 2
  max_framerate: 2 fps
  jpeg_quality: 40
  idle_framerate: 0.1 fps
  sw_awb: true          # gray-world auto white balance
  scale: 1.0            # boot default for the Resolution Scale select

# Runtime-adjustable controls (appear as HA entities)
number:
  - platform: p4_csi_camera
    camera_id: csi_cam
    name: "Camera JPEG Quality"
  - platform: p4_csi_camera
    camera_id: csi_cam
    type: white_balance_red
    name: "Camera WB Red"
  - platform: p4_csi_camera
    camera_id: csi_cam
    type: white_balance_green
    name: "Camera WB Green"
  - platform: p4_csi_camera
    camera_id: csi_cam
    type: white_balance_blue
    name: "Camera WB Blue"
  - platform: p4_csi_camera
    camera_id: csi_cam
    type: exposure_target
    name: "Camera AE Target"
  - platform: p4_csi_camera
    camera_id: csi_cam
    type: max_framerate
    name: "Camera Max Framerate"

switch:
  - platform: p4_csi_camera
    camera_id: csi_cam
    vertical_flip:
      name: "Camera Vertical Flip"
    horizontal_flip:
      name: "Camera Horizontal Flip"
    ae_lock:
      name: "Camera AE Lock"
    awb:
      name: "Camera Auto White Balance"

select:
  - platform: p4_csi_camera
    camera_id: csi_cam
    resolution_scale:
      name: "Camera Resolution Scale"
```

## Home Assistant Entities

| Entity | Type | Description |
|--------|------|-------------|
| Panel Camera | Camera | Live MJPEG stream |
| Camera JPEG Quality | Number (10–100) | JPEG compression quality (affects size, not latency) |
| Camera WB Red/Green/Blue | Number (0.1–4.0) | Software WB gains; mirror the live values every ~5 s while AWB runs |
| Camera AE Target | Number (2–200) | Desired mean brightness, held by the two-stage software AE (registers + digital gain) |
| Camera Max Framerate | Number (0.5–10 fps) | Streaming pace; applied immediately |
| Camera Resolution Scale | Select (100/75/50/25%) | PPA hardware downscale (1920×1080 → 1440×810 / 960×540 / 480×270) |
| Camera Vertical Flip | Switch | Flips image vertically (software, or PPA mirror while scaling) |
| Camera Horizontal Flip | Switch | Mirrors image horizontally (software, or PPA mirror while scaling) |
| Camera AE Lock | Switch | Freeze exposure at current values |
| Camera Auto White Balance | Switch | Toggle the gray-world AWB loop |
| Camera Low Light | Switch | Multiply the sensor frame length (VTS × `low_light_vts_mult`) so the AE buys brightness with up to N× longer exposure instead of gain — less grain, slower sensor fps (~30/N) and more motion blur. Turn off when the scene brightens |

All control entities have `entity_category: config` and appear under the device's configuration section.

## Configuration Options

| Option | Default | Description |
|--------|---------|-------------|
| `resolution` | `1928X1092` | Sensor resolution (native modes only) |
| `data_lanes` | `2` | MIPI CSI data lanes (1 or 2) |
| `max_framerate` | `2 fps` | Boot default for the Max Framerate number |
| `idle_framerate` | `0.1 fps` | Frame rate when no client is viewing |
| `jpeg_quality` | `40` | Initial JPEG quality (10–100) |
| `vertical_flip` / `horizontal_flip` | `false` | Initial flip states |
| `sw_gamma` / `sw_gain` / `sw_black` | `1.0` / `1.0` / `0` | Software tone curve; `sw_gain` is the AE loop's digital-gain stage (retuned live while unlocked) |
| `sw_wb_r` / `sw_wb_g` / `sw_wb_b` | `1.0` | Software WB gains (warm start for AWB) |
| `sw_awb` | `false` | Gray-world auto white balance on boot |
| `ae_lock` | `false` | Freeze exposure on boot |
| `low_light` | `false` | Low-light mode on boot (see the Camera Low Light switch) |
| `low_light_vts_mult` | `4` | VTS multiplier for low-light mode (2–16); 4 → VTS 4656 lines, max exposure ~132 ms |
| `scale` | `1.0` | Boot default for the Resolution Scale select (`0.75`/`0.5`/`0.25`) |
| `dont_init_ldo` | `false` | Set `true` when a `mipi_dsi` display shares the board (the YAML `esp_ldo` channel then powers both MIPI PHYs) |
| `reset_pin` / `power_pin` | — | GPIO for sensor reset/power (optional) |

## Important Notes

- **No `execute_from_psram`** — PSRAM-resident task stacks make any flash write (NVS/preferences/WiFi) trip the `cache_utils` assert and boot-loop.
- **`dont_init_ldo` + `esp_ldo` channel 3** — with a DSI display the YAML must own the MIPI PHY LDO; without a display, leave both out and `esp_video` powers it itself.
- **No `i2c:` for the camera bus** — `esp_video` manages its own SCCB/I2C for the sensor.
- **Requires `engineering_sample: true`** for ESP32-P4 rev1.3 boards (most Guition panels).
- **VFS support must stay enabled** — the video device needs `/dev/video0` filesystem access.
- **AE is two-stage with LIVE sensor registers** (proven 2026-09-30): exposure (0x3501) and analog gain (0x3508, 1.0–15.5×) carry the load — clean pre-ADC gain — and software digital gain covers only the residual the sensor ceiling cannot. The earlier "inert on this silicon" verdict (2026-09-28) was a misdiagnosis: its instrumentation was silently invisible (ESPHome compiles IDF-component logs out, and even `ESP_LOGE` never prints — driver diagnostics now route through the weak `ov02c10_diag_log()` hook into this component's logger), and the sensor turned out to be exactly the revision every public driver targets (`0x300c = 0x43`, full ID 0x560243 as in mainline Linux). Readback diagnostics (write drift, stream-time register dumps) stay in place and stay silent while healthy. Do **not** write 0x3503/0x5000 "manual mode" registers on this part — that once killed the stream, and Linux proves no unlock is needed.
- **Latency**: device-side is ~0.3–0.5 s at 50% scale / 4–5 fps; use smaller scales and higher framerates to reduce it. The `Pipeline: proc=...ms enc=...ms` log line (every 50 frames) shows the per-frame budget.

## Architecture

```
OV02C10 Sensor → MIPI CSI-2 (2-lane) → ESP32-P4 CSI Controller
    → ISP (debayer + gamma + AE steering via esp_ipa) → V4L2 /dev/video0 (RGB565)
    → [optional] PPA hardware downscale/mirror (DMA)
    → Software WB + tone LUTs (gray-world AWB + software AE feedback)
    → Hardware JPEG Encoder (rotating output slots)
    → publish queue → loopTask → ESPHome Camera API / web server → Home Assistant

cam_pipeline task (core 0): dequeue → scale → WB/tone → flips → encode
loopTask (core 1): LVGL, API, and image publishing
```

The heavy per-frame work runs in a dedicated FreeRTOS task pinned to core 0 so it
never stalls LVGL or the network stack on the main task. Images are published back
on the main task (where the API readers live) through a POD queue with slot leases,
so a slow client can never cause a torn frame. The sensor's exposure/gain registers
are written first and are live (closed-loop proven 2026-09-30); software digital
gain only covers the residual the sensor's ceiling cannot, so the picture keeps
clean pre-ADC gain as far as the hardware allows.

## Changes since the upstream version

Upstream base: [sullb/esphome-p4-csi-camera](https://github.com/sullb/esphome-p4-csi-camera) at `461aa9b`. Everything below is local work, grouped by feature:

**Auto white balance**
- Gray-world AWB loop: steers the software WB gains every frame until the channel means match; 25% IIR steps, 2% deadband, frozen on very dark/blown frames; warm-starts from the `sw_wb_*` values.
- "Camera Auto White Balance" switch; WB number entities mirror the live gains to HA every ~5 s.

**Auto exposure**
- The sensor-side AE-target register path (old-gen OV AE-band registers) is dead on rev1.3 boards, the prebuilt `esp_ipa` AGC provably never issues writes (instrumented sensor setters stayed silent across scene changes), and the sensor's real exposure/gain registers accept writes without affecting the image — so the AE Target number is enforced by a two-stage software loop: sensor registers first (dormant until a future finding), then digital gain on the residual, with a highlight-clip hold. Verified: register writes reach the sensor end-to-end (boot prints the queried ranges; the loop drove them to their ceilings), the image simply doesn't follow.
- Cross-check against the mainline Linux `ov02c10` driver (2026-09-30): identical exposure/gain encodings (0x3501 lines; 0x3508 = multiplier × 256), Linux never writes 0x3503 nor touches bit 7 of `0x5000 = 0xfd` (it gates an essential ISP path — clearing it killed our stream), and the part reports ID 0x560243 exactly as Linux expects. With driver logs finally visible (weak `ov02c10_diag_log()` hook — IDF-component `ESP_LOGx` never reaches the ESPHome console at any level), the 2026-09-28 "inert registers" verdict was falsified: closed-loop convergence mid-range (856 lines / 9.9× analog / 0.94× digital), dim-scene climb (1156 lines / 11.1× analog / 1.26× digital), every write read back clean, no drift. Two-stage AE = live registers first, digital residual second.
- Target range widened to 2–200 (default 100); "Camera AE Lock" freezes exposure; the AGC is permanently disabled at boot; `dump_config` prints the effective AE/WB configuration so boot logs are self-attributing. The periodic `AE:` line reports exposure lines, analog and digital gain.

**Processing pipeline**
- Dedicated `cam_pipeline` FreeRTOS task on core 0 (priority 2): dequeue → scale → WB/tone → flips → JPEG encode. loopTask (core 1) stays free for LVGL/API — the display no longer stutters while streaming.
- Frames are published back on loopTask through a POD FreeRTOS queue with shared_ptr slot leases (fixed a reader race and a memcpy-refcount corruption along the way).
- WB + tone curve fused into three per-channel LUTs (32/64/32 entries), applied two pixels per 32-bit store; stats (means/min/max/histogram/saturation) fold into the same pass.
- Fixed-rate pacing (wait subtracts the last cycle's work, not just elapsed time) plus a periodic `Pipeline: proc=...ms enc=...ms` log.
- Rotating JPEG output slots (3 × 1.5 MB) — a frame is never encoded into a buffer a reader still consumes; idle ticks skip the encode entirely.

**Resolution & framerate**
- "Camera Resolution Scale" select (100/75/50/25%): PPA hardware scale-rotate-mirror by DMA; flips fold into the same op while scaling; V4L2 buffer returns to the sensor right after the PPA copy. 75/50/25% map to the exact 12/16, 8/16, 4/16 PPA steps.
- "Camera Max Framerate" number (0.5–10 fps), applied live.

**Low-light mode**
- "Camera Low Light" switch (+ `low_light` / `low_light_vts_mult` YAML options): multiplies the sensor frame length (VTS, registers 0x380e/f) by the configured factor (default ×4 → 4656 lines, max exposure ~132 ms, sensor ~7.5 fps) so the AE buys dim-scene brightness with a longer exposure instead of analog + digital gain — cleaner shadow detail at the price of motion blur. Plumbs a new `ESP_CAM_SENSOR_VTS_VAL` sensor parameter through a private V4L2 CID (`V4L2_CID_CAMERA_SENSOR_VTS`); the driver derives the exposure maximum from the effective VTS, re-asserts it at every stream-on (a format re-apply would otherwise cancel it), and clamps exposure before any VTS shrink. The switch re-queries the exposure range so the AE climbs into the new ceiling on its own.

**Display coexistence**
- `dont_init_ldo` option: with a `mipi_dsi` display, the YAML `esp_ldo` channel becomes the single owner of MIPI-PHY power (LDO channel 3, both PHYs) instead of `esp_video` acquiring it and failing.
- Verified running camera + LVGL on the same board (JC8012P4A1).

**Fixes & housekeeping**
- Removed `execute_from_psram` guidance (PSRAM task stacks + flash writes = cache-disable assert boot loop; likely the cause of the "USB serial spurious resets" reported earlier).
- Workspace-path fixes in `__init__.py` for flattened checkouts.
- ISP gamma/brightness controls and software tone-mapping options (`sw_gamma/sw_gain/sw_black`).

## Vendored IDF components

`idf_components/` contains a **minimal, pruned copy of [Espressif's esp-video-components](https://github.com/espressif/esp-video-components)** (fork commit `3b96a69`, which adds the OV02C10 driver on top of upstream), so this repo is self-contained:

| Component | Version | Pruned to |
|-----------|---------|-----------|
| `esp_video` | 2.5.0 | build files + `include/`, `private_include/`, `src/` (no examples/test_apps); `esp_h264`/`usb_host_uvc` registry deps removed (device configs stay off) |
| `esp_cam_sensor` | 2.6.0 | build files + `include/`, `src/` + **only** `sensors/ov02c10/` (incl. its IPA JSON tuning); `Kconfig` rsources pruned to ov02c10 only |
| `esp_ipa` | 2.4.0 | build files + `include/`, `src/`, `tools/config/` (python codegen), only `lib/esp32p4/v5.5/libesp_ipa.a` |
| `esp_sccb_intf` | 0.0.9 | whole component (minus test_apps) |

The four must remain sibling directories — their manifests reference each other via `override_path`. `components/p4_csi_camera/__init__.py` registers `esp_video`, `esp_cam_sensor` and `esp_ipa` from this directory; `esp_sccb_intf` resolves through the sibling reference. To update: re-apply the OV02C10 driver commit and the two file edits (Kconfig rsources, manifest deps) on a newer upstream checkout.

All vendored code is © Espressif Systems, Apache-2.0 (see the `LICENSE` file in each directory).

## Component Structure

```
components/p4_csi_camera/
├── __init__.py                 # Config, codegen, sdkconfig options, IDF component wiring
├── p4_csi_camera.h             # Camera class: pipeline task, JPEG slots, PPA, AE/AWB state
├── p4_csi_camera.cpp           # V4L2 capture, fused LUTs, PPA scale, JPEG encode, publish queue
├── p4_csi_camera_number.h      # Number entities (quality, WB, AE target, framerate)
├── p4_csi_camera_switch.h      # Switch entities (flips, AE lock, AWB)
├── p4_csi_camera_select.h      # Select entity (resolution scale)
├── ov02c10_sensor.c/.h         # OV02C10 driver copies used for linkage keep-alive
├── ov02c10_*.h                 # Driver register/type/compat headers
├── idf_component.yml           # IDF dependency declaration
├── number/ switch/ select/     # Entity platform registrations
idf_components/                 # Vendored esp_video / esp_cam_sensor / esp_ipa / esp_sccb_intf
```

## Acknowledgments

This component would not exist without the work of:

- **[profi-max](https://github.com/profi-max/JC8012P4A1_BSP_ESP32P4)** — Board Support Package for the JC8012P4A1 with working camera demo code and OV02C10 driver.
- **[p1ngb4ck](https://github.com/p1ngb4ck/unofficial_guition_esp32p4_repo)** — Unofficial Guition ESP32-P4 schematics and ESPHome examples.
- **[jtenniswood / EspControl](https://github.com/jtenniswood/espcontrol)** — Device configuration and ESP32-P4 board setup reference.
- **[katzrydz](https://community.home-assistant.io/t/jc8012p4a1-guition-esp32-p4-esp32-c6/939971)** — HA Community thread with early ESP32-P4 camera/audio exploration.
- **[Espressif](https://github.com/espressif/esp-video-components)** — The `esp_video`, `esp_cam_sensor`, `esp_ipa`, and `esp_sccb_intf` components, vendored under `idf_components/` (Apache-2.0).
- **Linux kernel OV02C10 driver** (`drivers/media/i2c/ov02c10.c`, Copyright Intel Corporation, GPL-2.0) — Register init sequences referenced during early development.
- **[anton-malakhov/esphome_webcam](https://github.com/anton-malakhov/esphome_webcam)** — USB webcam ESPHome component whose camera API implementation pattern we followed.

## License

MIT — Use freely, attribution appreciated. The vendored IDF components under `idf_components/` remain Apache-2.0 (Espressif Systems).

## Contributing

Please do! Key areas that need attention:

1. Error recovery: sensor disconnect/reconnect handling (currently a hang needs a reboot)
2. Low-light refinements: the VTS lever is implemented ("Camera Low Light"); future ideas — auto mode (the AE itself extends VTS when it runs out of sensor range, instead of the manual switch), anti-flicker exposure quantization (~10 ms multiples under 50 Hz mains), sensor-side digital gain (0x350a, 24-bit ×65536, up to ~16×) as a third stage beyond the analog ceiling. 0x3503/0x5000 writes in the classic OV layout kill the sensor and must never be retried
3. Touchscreen sharing the sensor's SCCB pins (I2C GPIO7/8) — untested
4. Runtime sensor-format changes (native smaller modes) are not implemented
5. Validate `esp_ipa` tuning for OV02C10 beyond the shipped default JSON
