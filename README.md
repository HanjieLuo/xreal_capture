# XREAL Capture

**English** | [简体中文](README.zh-CN.md)

XREAL Capture records grayscale stereo images, angular velocity, acceleration, magnetic field measurements, and factory calibration data from XREAL Air 2 Ultra glasses on macOS. Each camera delivers about 30 frames per second, and the IMU delivers about 1,000 samples per second. Images, IMU samples, and magnetic field measurements share a device clock, so you can align them by timestamp.

## Demo

[![Watch the XREAL Capture demo on YouTube](docs/dashboard.png)](https://youtube.com/shorts/26IJASBmoqk?si=nPORZdn7XKEv1ZM4)

[▶ Watch the demo on YouTube](https://youtube.com/shorts/26IJASBmoqk?si=nPORZdn7XKEv1ZM4)

## Quick start

You need macOS 14 or later, the Xcode Command Line Tools, and CMake. Connect the glasses directly to your Mac with a USB-C cable that supports data transfer. Allow camera access when prompted on first launch. The project includes Dear ImGui.

From the project root, run the script to build the Release version and launch the app.

```sh
./build_and_run.sh
```

You can also run the build and launch commands individually from the project root.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
open build/xreal_capture.app
```

**Live** shows previews from both cameras and four charts for angular velocity (rad/s), acceleration (m/s²), magnetic field (µT), and exposure time (ms). The charts form a 2 × 2 grid to the right of the previews in wide windows and below them in narrow or portrait windows. Each chart shows its units and time window in the upper right and the latest readings below the plot. The exposure chart covers the last five seconds, with a line for the left camera and dots for the right. A `--` indicates an unavailable reading.

By default, the previews have the same orientation as the saved PGM images. Select **Rotate preview 180 degrees** to rotate only the previews. Open **Camera controls** to switch between automatic exposure and shutter priority or adjust exposure time and gain. **Timing** shows device time, presentation timestamps (PTS), and exposure. **Factory calibration** shows the factory calibration data, and **Device** shows device status and control readings. [View the dashboard](docs/dashboard.png)

Click **Record...** to choose a destination. The save dialog opens in the project's `data/` directory and suggests a session name based on the current date and time. You can change both the directory and the name. Click **Stop recording** to finish writing the session to disk. If you unplug the glasses and plug them back in, click **Reconnect**.

To run a five-second probe with recording enabled, use this command from the project root.

```sh
build/xreal_capture.app/Contents/MacOS/xreal_capture --probe 5 --record
```

With `--probe`, passing `--record` without a directory saves the session to `data/xreal-<date>-<time>-<milliseconds>/`. To choose a new session directory, use `--record data/session-01`. Relative paths start at the shell's current working directory.

After you click **Record...** or pass `--record`, the app waits for the first camera frame whose device timestamp passes a check against a recent IMU sample. That frame marks the start of the recording and triggers creation of the session directory. While waiting, the app uses incoming images, IMU samples, and raw bytes only for live display and clock alignment. It never writes those samples to disk. You can cancel the pending request at any time. The interface shows whether the app is waiting or recording. The command-line totals include samples received while waiting.

The session directory must be new. Press Ctrl-C to stop recording and flush the write queue. Running `--probe 5` on its own prints status without recording. Exit code `0` means stereo images, IMU samples, and calibration data were all available. Exit code `2` means some of these were unavailable or a recording request was still waiting for clock validation when the probe ended. Stereo PGM images use about 18.4 MB/s.

## 1. Raw data and decoding

### Camera buffers and frame telemetry

From the wearer's perspective, `cam0` is the left camera and `cam1` is the right. Both cameras share a single USB Video Class (UVC) stream. Each buffer holds an image from one camera. AVFoundation delivers a native `640 × 241` YUY2 buffer (Core Video format `yuvs`) on macOS. These dimensions describe the **transport layout**. After decoding, each saved image is 480 pixels wide and 640 pixels high.

![How a camera buffer splits into a single image and its telemetry](docs/frame-layout.en.svg)

| Buffer location (zero-based) | How to read it | Result |
| --- | --- | --- |
| Rows 0–239 | Take the first 1,280 bytes of each row for a total of 307,200 bytes. Reorder the 128 blocks of 2,400 bytes each using the fixed permutation and the frame's phase. Map each pixel to PGM coordinates using the formula for its camera below. | One 8-bit grayscale fisheye image with the original pixel values and lens distortion. |
| First 640 bytes of row 240 | Start at `base + 240 × bytesPerRow`. Use the current buffer's `bytesPerRow`, which can include alignment padding. Copy these 640 bytes verbatim into `m`. | The frame's telemetry, including its timestamp, sequence number, and camera ID. Skip the rest of the row and any row padding. |

The table below describes the fields decoded from `m` with the firmware and macOS pixel format used for the sample recording. The app saves all 640 bytes for verification and further decoding. It discards the rest of the raw UVC frame after decoding. [Camera callback](src/camera.mm) · [Pixel and telemetry decoder](src/capture.cpp)

| Telemetry bytes | Encoding | Meaning |
| --- | --- | --- |
| `m[0:8]` | Little-endian unsigned 64-bit integer, in ns. | Full device timestamp for this frame. `m[0:5]` holds the low 40 bits. |
| `m[18:20]` | Little-endian unsigned 16-bit integer. | Stereo sequence number shared by both cameras. The 16-bit value wraps from 65535 to 0. |
| `m[51:53]`, `m[53:55]` | Two little-endian 16-bit integers. | Width (640) and height (480) before transposition. The app uses these fields to reject invalid buffers at startup. |
| `m[59]` | 0 for cam0 (left), 1 for cam1 (right). | Identifies the camera. The two frames of a pair can arrive in either order. |

**PGM orientation and calibration.** When the wearer looks straight ahead with their head level, the top of the image corresponds to the top of the scene. The PGM origin is the upper-left corner. Column `u` increases to the right and row `v` increases downward. After descrambling, treat the 307,200 bytes as 480 rows of 640 columns, with zero-based row and column indices `(r, c)`. The sensors have different mounting orientations, so the mapping depends on the camera.

| Camera | PGM pixel `(u, v)` | Factory calibration on the sample device |
| --- | --- | --- |
| Left `cam0` | `(r, 639 − c)` | `SLAM_camera.device_1` |
| Right `cam1` | `(479 − r, c)` | `SLAM_camera.device_2` |

Saving an image changes only the pixel positions. It preserves all 8-bit grayscale values and the fisheye distortion. You can apply the `fisheye624` focal lengths, principal point, and distortion coefficients from the corresponding calibration entry directly to each PGM. The images have undergone neither undistortion nor stereo rectification.

**Pixel format.** Each image byte in the YUY2 payload represents one grayscale pixel. The app reads native `yuvs` to preserve these values. Converting to `2vuy` changes some pixels and creates jagged edges in high-contrast areas. The crops below show the same region of the left frame with `seq=42` in `first_capture`.

![Magnified edge from the same frame, with jagged edges in 2vuy on the left and native YUY2 on the right](docs/pixel-format-comparison.png)

**Black lines in the corners.** With `(0, 0)` at the upper left, each PGM contains a 128-pixel black line. It runs along the lower left of the left image (`u=0, v=512..639`) and the upper right of the right image (`u=479, v=0..127`), including both endpoints. These pixels correspond to the first 128 zero bytes after descrambling. The decoder selects the block with the lowest sum over its first 128 bytes as the start of the image. The original intensities for that exposure cannot be recovered from the available data, so the PGM retains the zeros. You can mask these pixels during feature extraction. [Descrambling code](src/capture.cpp)

### IMU and magnetometer HID reports

IOKit receives report `p` from the sensor's HID interface. Each report in `first_capture` is 512 bytes long. Bytes 0–41 contain inertial measurements and temperature. Bytes 42–53 and byte 62 carry magnetic field data and an update flag. The app saves the full report to `imu_reports.bin`. Byte offsets below are zero-based, ranges include both endpoints, and multibyte integers are little-endian. [Report callback](src/hid.mm) · [Report parser](src/capture.cpp)

| Bytes | Type and meaning | Decoding |
| --- | --- | --- |
| 0–1 | Report type `01 02` | Identifies an IMU sample report. |
| 2–3 | Signed 16-bit temperature count | `25 + count / 132.48` in °C. |
| 4–11 | Unsigned 64-bit device counter | IMU sample time in ns. |
| 12–13, 14–17, 18–26 | Gyroscope scale as a 16-bit numerator and a 32-bit denominator, followed by signed 24-bit X, Y, Z readings | Multiply each reading by the numerator divided by the denominator, then by `π/180` to obtain rad/s. |
| 27–28, 29–32, 33–41 | Accelerometer scale as a 16-bit numerator and a 32-bit denominator, followed by signed 24-bit X, Y, Z readings | Multiply each reading by the numerator divided by the denominator, then by `9.80665` to obtain m/s². |
| 42–43, 44–47 | Unsigned 16-bit zero point and unsigned 32-bit denominator | Magnetic field conversion parameters. The sample device reports 32768 and 1024, respectively. |
| 48–49, 50–51, 52–53 | Three unsigned 16-bit magnetic field counts in report order (X, Y, Z) | For each axis, compute `100 × (count − zero point) / denominator` in µT. |
| 62 | Magnetic field update flag | A value of 1 marks a new measurement. A value of 0 means the device has flagged no new measurement. |

The app writes angular velocity and acceleration to `imu.csv` in sensor axis order. The readings retain sensor biases, and acceleration includes gravity. It converts magnetic field readings to microteslas (µT) in report axis order and writes each new measurement to `mag.csv`. [Magnetometer protocol reference](https://github.laiyagushi.com/taowen/ar-glass-lib/blob/main/README.md)

### Factory calibration and device controls

`factory_calibration.json` contains the factory calibration text returned by the glasses over HID. The app reads and sets camera exposure and gain through UVC VideoControl interface 3. Section 3 explains when the app reads the exposure time for each frame. [Calibration reader](src/hid.mm) · [Exposure reader](src/exposure.mm)

Open **Live → Camera controls** to adjust both cameras together while previewing or recording. The app sends a new value when you release a slider, then displays both the requested value and the value reported by the camera. Click **Refresh readback** to query the current settings again.

| Control | Range on the sample device | How it works |
| --- | --- | --- |
| Exposure mode | **Auto** (2), **Shutter priority** (4) | Auto lets the device adjust exposure and gain. Shutter priority enables both manual controls below. |
| Exposure time | 0.1–15.9 ms | The slider sends values in 0.1 ms steps. The device may approximate the request. For example, the sample device reported 9.7 ms for a 10.0 ms request. The chart shows the readings obtained for each frame. |
| Gain | 100–787 | Raw UVC integer. The sample device provides no conversion to dB or a gain multiplier. |

On the sample device, changing zoom, rotation, brightness, contrast, backlight compensation, hue, saturation, sharpness, white balance, auto hue, or power line frequency had no observable effect. Gamma returned no usable reading. The meanings of the selectors on extension unit 4 are unknown. [UVC protocol notes](https://github.com/sean9061/xreal-air2ultra-camera/blob/main/docs/PROTOCOL.md#uvc-controls-video-control-interface-3)

## 2. Recording files and fields

All examples use the local recording in `data/first_capture/`. Git excludes this directory. The session contains 379 individual frames, including 189 complete stereo pairs, and 6,389 IMU samples. A separate file, `mag.csv`, contains 2,608 new magnetic field measurements (about 408 Hz). All paths below are relative to the session directory.

| File | Contents | How to read it |
| --- | --- | --- |
| `cam0/*.pgm`, `cam1/*.pgm` | One upright grayscale image per frame. Descrambled pixels use the image coordinates of the corresponding factory calibration. | Binary PGM (P5) with the header `P5\n480 640\n255\n` followed by grayscale pixels in row order. The filename is **`<timestamp_device_ns>.pgm`**, for example `cam0/133034175563.pgm`. This timestamp shares the IMU clock. Duplicate timestamps from the same camera get suffixes `_2`, `_3`, and so on. Use `frames.csv.filename` for the actual path. |
| `telemetry.bin` | 640 raw telemetry bytes per saved frame | Seek to `frames.csv.telemetry_offset` and read 640 bytes. Both cameras share this file. |
| `imu_reports.bin` | One raw HID report per valid IMU sample | Use `raw_offset` and `raw_bytes` from `imu.csv` or `mag.csv` to read the same report. |
| `frames.csv` | One row per saved image | Image path, telemetry offset, device and Mac timestamps, and exposure time. |
| `imu.csv` | One row per IMU sample | Device and Mac timestamps, angular velocity, acceleration, temperature, and a reference to the raw report. |
| `mag.csv` | One row per valid magnetic field measurement flagged as new by the device | Report timestamps, three magnetic field components (µT), and a reference to the raw report. |
| `pairs.csv` | One row per complete stereo pair, matched by sequence number during capture | Use the two row indices to retrieve the left and right frames from `frames.csv`. You can also read individual frames independently. |
| `factory_calibration.json` | Factory calibration from the device | Present only if the app successfully reads the calibration. Preserves the vendor's models, parameters, names, and coordinate conventions. |
| `device.txt` | Summary of device and stream status when recording stops | One `key = value` per line, including device details, a snapshot of exposure controls, and any write errors. |

### Timestamp names and clock domains

Timestamp names follow the pattern **event or purpose + clock domain + unit**. Within one continuous recording, you can subtract any two valid timestamps that share the same complete clock domain suffix. The result is in nanoseconds. The prefixes identify the events you are comparing. To align images, IMU samples, and magnetic field measurements, use `timestamp_device_ns` in all three tables.

| Suffix | Clock and scope | Comparable fields |
| --- | --- | --- |
| `_device_ns` | Shared clock for one pair of glasses during a single power cycle | `frames.csv.timestamp_device_ns` marks a frame, `imu.csv.timestamp_device_ns` marks an IMU sample, and `mag.csv.timestamp_device_ns` comes from the HID report carrying the measurement. The stereo table adds `cam0_` or `cam1_` to the same field name. Every row has a valid device timestamp, including the first. |
| `_host_ns` | Monotonic clock on one Mac during a single boot | `arrival_host_ns` records delivery time for the camera and IMU. The camera's `pts_host_ns` expresses its PTS on this clock. Both streams have a fitted `estimated_host_ns`. These fields share a unit and time origin, but describe different events and have different estimation errors. |
| `_avsession_ns` | Clock of the current AVFoundation capture session | `pts_avsession_ns` is the video PTS. The app converts that same PTS to the Mac's monotonic clock for `pts_host_ns`. |

The suffix `_ns` alone specifies only the unit. `exposure_duration_ns` is a duration. `raw_counter_u40_ns` is the 40-bit camera counter sent with each frame. It wraps every 1,099.511627776 seconds. To compare its low 32 bits with the first four telemetry bytes, use `raw_counter_u40_ns & 0xffffffff`.

### `frames.csv` · One row per image

| Column | Source, meaning, and units |
| --- | --- |
| `eye` | Camera ID from telemetry. 0 is left (`cam0/`) and 1 is right (`cam1/`). |
| `seq` | 16-bit stereo sequence number from telemetry. It repeats in long recordings, so use it together with the timestamp. |
| `pts_avsession_ns` | AVFoundation presentation timestamp (PTS) on the capture session clock, in ns. |
| `pts_host_ns` | The same PTS converted to the Mac's monotonic clock, in ns. |
| `arrival_host_ns` | Mac monotonic time at the video callback, in ns. Useful for analyzing delivery latency. |
| `estimated_host_ns` | Estimated Mac time in ns, derived from the camera counter using a clock model fitted during capture. |
| `filename` | Actual PGM path relative to the session directory. |
| `telemetry_offset` | Starting byte offset of the telemetry row in `telemetry.bin`. The first row starts at 0. |
| `raw_counter_u40_ns` | Low 40 bits of the camera counter decoded directly from telemetry, in ns. |
| `timestamp_device_ns` | Full frame timestamp from telemetry, in ns, saved after clock validation. You can subtract `imu.csv.timestamp_device_ns` directly from it. This value determines the PGM filename. |
| `exposure_duration_ns` | Exposure duration in ns. A positive integer indicates a valid reading. A value of `-1` indicates a failed read or invalid value. |

Missing PTS values and host estimates that are not yet available appear as empty cells. Use `timestamp_device_ns` to compute frame intervals or align images with IMU samples.

### `imu.csv` · One row per IMU sample

| Column | Source, meaning, and units |
| --- | --- |
| `timestamp_device_ns` | Device sample time from report bytes 4–11, in ns. |
| `arrival_host_ns` | Mac monotonic timestamp assigned by macOS to the HID input, in ns. The app uses the callback time if macOS supplies no timestamp. |
| `estimated_host_ns` | Mac time estimated from device time using the fitted clock model, in ns. Empty until the fit is ready. |
| `gx_rad_s`, `gy_rad_s`, `gz_rad_s` | Measured angular velocity about the sensor's X, Y, and Z axes, in rad/s. |
| `ax_m_s2`, `ay_m_s2`, `az_m_s2` | Measured acceleration along the sensor's X, Y, and Z axes, in m/s². |
| `temperature_c` | Reported temperature converted to °C. |
| `raw_offset` | Starting byte offset of this report in `imu_reports.bin`. |
| `raw_bytes` | Number of bytes written for this report. |

### `mag.csv` · One row per new magnetic field measurement

The app writes a row when the device flags a new measurement (`p[62] == 1`), all required fields are present, and the conversion denominator is positive. Consecutive new measurements can have identical values. If a session has no valid measurements, the file contains only the header.

| Column | Source, meaning, and units |
| --- | --- |
| `timestamp_device_ns` | Device time of the HID report carrying the measurement, in ns. It matches the corresponding `imu.csv` row. The magnetometer's own sampling instant is unknown. |
| `arrival_host_ns` | Arrival time of the same report on the Mac's monotonic clock, in ns. |
| `estimated_host_ns` | Mac time estimated from the report's device time using the IMU clock model, in ns. Empty until the fit is ready. |
| `mx_uT`, `my_uT`, `mz_uT` | Magnetic field components along the magnetometer's X, Y, and Z axes, in µT. Values follow report axis order with no factory rotation, hard-iron correction, or soft-iron correction applied. |
| `raw_offset`, `raw_bytes` | Starting byte offset and length of the report in `imu_reports.bin`. Both match the corresponding `imu.csv` row. |

Run this example from the project root to read the device timestamp and three components of the first magnetic field measurement.

```python
import csv
from pathlib import Path

d = Path("data/first_capture")
with (d / "mag.csv").open() as f:
    row = next(csv.DictReader(f))
field_uT = tuple(float(row[k]) for k in ("mx_uT", "my_uT", "mz_uT"))
print(row["timestamp_device_ns"], field_uT)  # 131702426479 (12.9882812, -84.6679688, -113.085938)
```

### `pairs.csv` · One row per complete stereo pair

For stereo calibration or disparity estimation, use the two indices in `pairs.csv` to look up the left and right frames. **Indices start at 0 and count data rows in the original order of `frames.csv` in the same session, excluding the header.** Both cameras share the row numbering. The right frame may come first, and other frames may appear between the two. Look up both rows before sorting or filtering.

| Column | Meaning |
| --- | --- |
| `cam0_frame_index` | Row index of the left frame in `frames.csv`. |
| `cam1_frame_index` | Row index of the right frame in `frames.csv`. |
| `cam0_timestamp_device_ns`, `cam1_timestamp_device_ns` | Copies of `timestamp_device_ns` from the left and right rows, respectively. Use them to verify the indices or calculate the time difference between cameras. |

The first pair in `first_capture` has left index 2 and right index 1. Run the following code from the project root to read both image paths. The same rows also contain `seq`, exposure duration, and the other frame fields.

```python
import csv
from pathlib import Path

d = Path("data/first_capture")
with (d / "frames.csv").open() as f:
    frames = list(csv.DictReader(f))
with (d / "pairs.csv").open() as f:
    pair = next(csv.DictReader(f))

left = frames[int(pair["cam0_frame_index"])]
right = frames[int(pair["cam1_frame_index"])]
assert left["timestamp_device_ns"] == pair["cam0_timestamp_device_ns"]
assert right["timestamp_device_ns"] == pair["cam1_timestamp_device_ns"]
print(left["filename"], right["filename"])  # cam0/131700842687.pgm cam1/131700859062.pgm
```

### `factory_calibration.json` and `device.txt`

| Calibration group | Fields on the sample device |
| --- | --- |
| `SLAM_camera.device_1/2` | `camera_model=fisheye624`. `resolution` lists width and height. `fc` holds focal lengths and `cc` the principal point, both in pixels. `kc` holds the distortion coefficients. `imu_p_cam` gives translation in meters. `imu_q_cam` uses the vendor's JPL quaternion order `qx,qy,qz,qw`. The camera centers are about 137.31 mm apart. Both cameras report `rolling_shutter_time` of 0. On this device, left `cam0` maps to `device_1` and right `cam1` to `device_2`. |
| `IMU.device_1` | Accelerometer and gyroscope biases, scale factors, axis misalignment, temperature terms, gravity sensitivity, `imu_intrinsics`, and `imu_noises`. Magnetometer calibration includes `mag_bias` (bias), `scale_mag` (scale), `skew_mag` (axis misalignment), and `gyro_q_mag` (vendor-defined relative orientation). |
| Other top-level keys | `RGB_camera` holds the RGB camera configuration. `display` and `display_distortion` describe the geometry and distortion of both displays. `FSN`, `glasses_version`, and `last_modified_time` identify the device and calibration. Fields vary by device. |

In `device.txt`, `record_start_device_ns` and `record_start_host_ns` give the device timestamp and host callback time of the first recorded frame. Subsequent frames and IMU samples must meet both start time thresholds. The first frame can precede the first saved IMU sample. If a stereo pair straddles the start, the app saves only the frame that meets both thresholds.

- The USB/HID, AVFoundation, model, serial number, static ID, and MCU/DP/DSP firmware fields describe the device and connection. `Brightness level` and `Display mode` describe the display settings.
- `Camera`, `IMU`, and `Calibration` show the status of each channel. An empty `Recording error` means the recorder reported no write errors. `PGM orientation` records the image orientation and calibration IDs.
- `UVC AE mode` and `UVC gain` show the exposure mode and gain from the latest settings snapshot. `UVC exposure current/minimum/maximum/default (100 us)` gives the current, minimum, maximum, and default exposure values at query time in units of 100 µs. `uvc_exposure_read_host_ns` records the Mac's monotonic time immediately after reading the current value. If the device or a query is unavailable, the app records a status message.

## 3. Frame timestamps, IMU timing, and exposure

### Shared device time for images and IMU samples

The first eight bytes of camera telemetry and bytes 4–11 of each IMU report both contain a 64-bit device timestamp in nanoseconds. Read them as little-endian integers to compare them directly on the same timeline. `raw_counter_u40_ns` holds the low 40 bits of the camera timestamp.

Before recording starts, the app checks the camera timestamp against a recent IMU sample. It computes the signed difference between the video's `pts_host_ns` and the latest IMU sample's `arrival_host_ns`. If the absolute difference is less than 250 ms, it adds the signed difference to the IMU device timestamp to estimate the frame time. The camera's full device timestamp passes the check only if it differs from the estimate by less than 120 ms. The app uses Mac time for this check and saves the nanosecond value reported by the glasses.

If the IMU reference briefly becomes unavailable, the app can keep recording while the camera counter remains consistent with the last verified reference. After a long gap or a conflicting reading, it waits for another successful check. If the IMU clock moves backward or the verified mapping between the unwrapped camera counter and device time changes, the recorder stops writing and logs the reason in `Recording error` in `device.txt`.

**Alignment example.** The left frame with `seq=42` has a timestamp of 133,034,175,563 ns and the path `cam0/133034175563.pgm`. The table lists the stereo pair and the two surrounding IMU samples in device time order.

| Event | `timestamp_device_ns` (ns) | Relative to the left frame |
| --- | ---: | ---: |
| Previous IMU sample | 133,033,424,979 | −750.584 µs |
| Left frame (cam0) | 133,034,175,563 | 0 |
| Right frame (cam1) | 133,034,191,896 | +16.333 µs |
| Next IMU sample | 133,034,423,979 | +248.416 µs |

The preceding IMU sample is 750.584 µs before the left frame and the next sample is 248.416 µs after it. Both frames have the same `seq`. The right frame starts 16.333 µs after the left.

### Exposure duration and frame timestamps

When the Mac receives a frame, the AVFoundation callback decodes the image and immediately reads the EXIF exposure duration from the frame attachments. If that value is missing or invalid, the app queries the current UVC exposure setting in the same callback before passing the frame to the recorder. Automatic exposure can change between the exposure and the query, so this fallback reflects the setting at query time only.

The app writes valid durations to `frames.csv.exposure_duration_ns` in nanoseconds. It writes `-1` if no valid reading is available, including when the frame has no exposure metadata and a user action occupies the UVC interface. [Camera callback](src/camera.mm) · [Exposure reader](src/exposure.mm)

**What the frame timestamp marks.** Camera–IMU synchronization calibration places each frame's `timestamp_device_ns` in `frames.csv` at the **start of exposure for the entire sensor** of that camera. Both cameras use a global shutter. All pixels on a given sensor start and finish exposure together. Given frame timestamp `T` and a valid `exposure_duration_ns` of `E`, the exposure midpoint is `T + E/2` and the end is `T + E`.

![Exposure timeline for the left frame with seq=42 in first_capture. All pixels start at T, reach the midpoint 2 ms later, and finish 4 ms after T.](docs/exposure-timeline.en.svg)

**Camera–IMU calibration offset.** With the frame timestamp at the start of exposure, the calibrated `offset_video_imu` on the sample device is approximately **−1.117089 ms**. By default, the conversion script writes `"offset_video_imu": -1117089` (ns) to `config.json` for either camera. `sensor_data.csv` retains each sensor's original `timestamp_device_ns`. Electronic image stabilization (EIS) adds this offset to each IMU timestamp, shifting the sample 1,117,089 ns earlier before aligning it with the image's exposure midpoint. [Conversion script](scripts/convert_to_autosync2.py)

## 4. Reading device timestamps from raw bytes

Run this example from the project root to read a left frame's device timestamp from `telemetry.bin` and the device timestamp of the closest preceding IMU sample from `imu_reports.bin`.

```python
import csv
from pathlib import Path

d = Path("data/first_capture")
with (d / "frames.csv").open() as f:
    frame = next(r for r in csv.DictReader(f) if r["eye"] == "0" and r["seq"] == "42")
with (d / "telemetry.bin").open("rb") as f:
    f.seek(int(frame["telemetry_offset"]))
    m = f.read(640)
frame_time = int.from_bytes(m[:8], "little")
print(frame["filename"], frame_time)  # cam0/133034175563.pgm 133034175563

with (d / "imu.csv").open() as f:
    before = max((r for r in csv.DictReader(f) if int(r["timestamp_device_ns"]) <= frame_time),
                 key=lambda r: int(r["timestamp_device_ns"]))
with (d / "imu_reports.bin").open("rb") as f:
    f.seek(int(before["raw_offset"]))
    p = f.read(int(before["raw_bytes"]))
print(int.from_bytes(p[4:12], "little"))  # 133033424979
```

The stereo descrambler, IMU decoder, and calibration reader draw on community drivers. All telemetry offsets here refer to the byte order of native YUY2 buffers delivered by AVFoundation on the sample Mac. [myXreal](https://github.com/mazeasdamien/myXreal) · [macOS camera protocol](https://github.com/sean9061/xreal-air2ultra-camera/blob/main/docs/PROTOCOL.md) · [ar-drivers-rs](https://github.com/badicsalex/ar-drivers-rs/blob/master/src/nreal_air.rs) · [XRealDesk](https://github.com/PlunderStruck/XRealDesk) · [Apple capture session clock](https://developer.apple.com/documentation/avfoundation/avcapturesession/synchronizationclock)

## Contact information

Hanjie Luo [luohanjie@gmail.com](mailto:luohanjie@gmail.com)
