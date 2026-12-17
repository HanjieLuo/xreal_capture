# XREAL Capture

[English](README.md) | **简体中文**

在 macOS 上采集 XREAL Air 2 Ultra 的双目灰度图像、角速度、加速度、磁场和原厂标定。相机每眼约 30 帧/秒，IMU 约 1,000 条/秒。图像、惯性测量和磁场观测均可按设备时间戳读取。

## 演示视频

[![在 YouTube 上观看 XREAL Capture 演示视频](docs/dashboard.png)](https://youtube.com/shorts/26IJASBmoqk?si=nPORZdn7XKEv1ZM4)

[▶ 在 YouTube 上观看演示视频](https://youtube.com/shorts/26IJASBmoqk?si=nPORZdn7XKEv1ZM4)

## 快速开始

需要 macOS 14 或以上、Xcode Command Line Tools 和 CMake。用支持数据传输的 USB-C 线直连眼镜，首次打开时允许相机访问。项目自带 Dear ImGui。

在项目根目录运行脚本，构建 Release 版本并启动采集器。

```sh
./build_and_run.sh
```

也可以在项目根目录逐条运行构建和启动命令。

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
open build/xreal_capture.app
```

**Live** 同屏显示左右眼预览和四张独立图表，分别是角速度（rad/s）、加速度（m/s²）、磁场（µT）、曝光时长（ms）。图表始终排成两行两列，宽屏时位于预览右侧，窄屏或竖屏时位于预览下方。每张图的右上角标注单位和时间窗口，下方显示各条曲线的当前读数。曝光图显示最近 5 秒的读数，左眼用线、右眼用点，`--` 表示当前读数不可用。预览默认与保存的 PGM 同向。勾选 **Rotate preview 180 degrees** 可单独旋转窗口里的画面。点击 **Camera controls** 打开浮层，可切换自动曝光与快门优先、调整曝光和增益。**Timing** 显示设备时间、PTS 和曝光。**Factory calibration** 显示原厂标定，**Device** 显示设备状态与控制读数。[界面截图](docs/dashboard.png)

点击 **Record...** 后，保存窗口默认打开项目的 `data/` 目录，并按日期和时间生成会话名。可以更换目录和名称。点击 **Stop recording** 完成写盘。重新插拔眼镜后，点击 **Reconnect** 连接。

也可以从项目根目录运行以下命令，采集 5 秒。

```sh
build/xreal_capture.app/Contents/MacOS/xreal_capture --probe 5 --record
```

在 `--probe` 命令中，`--record` 后不指定目录时，本次录制会保存到 `data/xreal-<日期>-<时间>-<毫秒>/`。也可以用 `--record data/session-01` 指定新的会话目录，相对路径从命令行当前目录起算。

点击 **Record...** 或指定 `--record` 后，程序等待第一张设备时间通过近期 IMU 校验的图像。该帧是录制起点，程序此时创建会话目录。等待期间的图像、IMU 和原始字节只用于实时显示和对时，均不写盘，也不回填。等待时取消会直接结束请求。界面区分等待和正在录制，命令行显示的接收总数包含等待期间的样本。

录制目录必须是新目录。Ctrl-C 会结束录制并排空写盘队列。`--probe 5` 单独使用时只打印状态，退出码 0 表示双目、IMU、标定都可用，2 表示部分可用或录制结束前仍未通过设备时钟校验。双目 PGM 约占 18.4 MB/s。

## 1. 原始数据与解码

### 相机 · 一个缓冲区，一张单眼图，一段遥测

佩戴眼镜时，左侧相机对应 `cam0`，右侧相机对应 `cam1`。两眼共用一条 USB Video Class（UVC）视频流，每个缓冲区只装一只眼的图像。macOS 的 AVFoundation 每次给采集器一个 `640 × 241` 的原生 YUY2 视频缓冲区（Core Video 标识 `yuvs`）。这里的行描述**传输布局**。按下表重排后，最终保存的图像宽 480、高 640。

![相机缓冲区如何拆成单眼图像和遥测](docs/frame-layout.svg)

| 缓冲区位置（从 0 开始） | 怎样读取 | 得到什么 |
| --- | --- | --- |
| 第 0～239 行 | 从每行起点取 1,280 字节，共 307,200 字节。按固定顺序和本帧相位重排 128 个 2,400 字节的块，随后按下方公式将每个像素放入对应眼的 PGM 坐标。 | 一张 8 位灰度鱼眼图，保持像素值和镜头畸变。 |
| 第 240 行的前 640 字节 | 起点为 `base + 240 × bytesPerRow`。`bytesPerRow` 取自当前缓冲区，可包含内存对齐填充。逐字节复制这段内容为 `m`。 | 本帧的遥测行，即设备随图像传来的时间、序号、眼别等信息。该行其余字节和各行填充跳过。 |

本机固件及 macOS 像素格式下，可从 `m` 读出以下字段。保留全部 640 字节便于复核或解码其他字段。完整 UVC 传输帧未落盘。[相机回调](src/camera.mm) · [像素与遥测解码](src/capture.cpp)

| 遥测字节 | 解法 | 含义 |
| --- | --- | --- |
| `m[0:8]` | 小端 64 位无符号整数，单位 ns。 | 该帧的完整设备时间戳。`m[0:5]` 是它的低 40 位。 |
| `m[18:20]` | 小端 16 位无符号整数。 | 采集器使用的双目配对序号，两眼共享，低 16 位在 65535 之后回到 0。 |
| `m[51:53]`、`m[53:55]` | 两个小端 16 位整数。 | 转置前的宽 640、高 480。采集器用这两个字段过滤启动时的无效缓冲。 |
| `m[59]` | 0 对应 cam0（左），1 对应 cam1（右）。 | 同一对的左右眼可以按任意顺序到达。 |

**PGM 的方向与标定。** 佩戴眼镜平视时，图像上方对应场景上方。以 PGM 左上角为原点，列号 `u` 向右增大，行号 `v` 向下增大。解扰后，把 307,200 字节看成 480 行 × 640 列，某字节的行列为 `(r, c)`，从 0 开始计数。两眼的传感器安装方向不同，同一字节位置在各自的 PGM 中按下表定位。

| 图像 | PGM 像素位置 `(u, v)` | 本机对应的原厂标定 |
| --- | --- | --- |
| 左眼 `cam0` | `(r, 639 − c)` | `SLAM_camera.device_1` |
| 右眼 `cam1` | `(479 − r, c)` | `SLAM_camera.device_2` |

保存时只重排像素位置，所有 8 位灰度值与鱼眼畸变均保留。对 PGM 应用本机的 `fisheye624` 标定时，可直接使用表中相机的焦距、主点和畸变参数。PGM 本身仍是未经去畸变和双目校正的单眼图。

**像素格式。** YUY2 载荷中的每个图像字节都是一个灰度像素。采集器读取原生 `yuvs`，以保留这些灰度值。转换为 `2vuy` 会改变部分像素，使高对比度边缘出现锯齿。下图为 `first_capture` 左眼 `seq=42` 同一帧的局部放大。

![同帧边缘对比，左侧 2vuy 可见锯齿，右侧原生 YUY2](docs/pixel-format-comparison.png)

**角落黑线。** 以 PGM 左上角为 `(0, 0)`，左眼左下角 `u=0, v=512..639` 和右眼右上角 `u=479, v=0..127` 各有一段 128 像素的黑线（含两端）。它们对应解扰后开头的 128 个零字节。解码器以开头 128 字节亮度总和最小的块作为图像起点。现有数据无法恢复这些位置在该次曝光中的真实亮度，PGM 保留零值。做特征提取时可以用掩膜排除这两段。[解扰实现](src/capture.cpp)

### IMU 与磁力计 · HID 报告格式

IOKit 从传感器 HID 接口收到报告 `p`。在 `first_capture` 中，每份报告为 512 字节。字节 0～41 包含惯性数据和温度，字节 42～53 及 62 包含磁场数据和更新标志。录制器把完整报告保存到 `imu_reports.bin`。下表的偏移从 0 开始，区间含两端，多字节整数按小端读取。[报告回调](src/hid.mm) · [报告解析](src/capture.cpp)

| 字节 | 类型与含义 | 解码后的量 |
| --- | --- | --- |
| 0～1 | 类型标识 `01 02` | 识别 IMU 采样报告。 |
| 2～3 | 有符号 16 位温度计数 | `25 + 计数 / 132.48`，单位 °C。 |
| 4～11 | 无符号 64 位设备计数 | IMU 采样时间，单位 ns。 |
| 12～13、14～17、18～26 | 陀螺仪倍率的 16 位分子和 32 位分母，随后是 X、Y、Z 三个有符号 24 位读数 | 每轴乘以分子/分母，再乘以 `π/180`，得到 rad/s。 |
| 27～28、29～32、33～41 | 加速度计倍率的 16 位分子和 32 位分母，随后是 X、Y、Z 三个有符号 24 位读数 | 每轴乘以分子/分母，再乘以 `9.80665`，得到 m/s²。 |
| 42～43、44～47 | 无符号 16 位零点和无符号 32 位分母 | 磁场换算参数。本机样例分别为 32768 和 1024。 |
| 48～49、50～51、52～53 | 三个无符号 16 位磁场计数，按报告中的轴顺序 X、Y、Z | 各轴磁场强度为 `100 × (计数 − 零点) / 分母`，单位 µT。 |
| 62 | 磁场更新标志 | 1 表示设备标记本报告含新观测，0 表示没有新的观测标记。 |

角速度和加速度按传感器轴序写入 `imu.csv`，加速度包含重力，读数保留偏置。磁场按报告轴序换算为微特斯拉（µT），每条新观测写入 `mag.csv`。[磁场协议参考](https://github.laiyagushi.com/taowen/ar-glass-lib/blob/main/README.md)

### 原厂标定与设备控制

`factory_calibration.json` 保存眼镜通过 HID 返回的原厂标定文本。相机曝光与增益通过视频控制接口 3 读取和设置。每帧的曝光时长与读取时刻见第 3 节。[标定读取](src/hid.mm) · [曝光读取](src/exposure.mm)

在 **Live → Camera controls** 中可一边预览或录制，一边调整相机。两眼共用这组设置。滑块松开时写入，界面随后显示请求值和相机回读值。**Refresh readback** 可重新读取当前设置。

| 控件 | 本机范围 | 使用方法 |
| --- | --- | --- |
| 曝光模式 | **Auto**（2）、**Shutter priority**（4） | 自动模式由设备调节曝光与增益。选择快门优先后可手动调节下面两项。 |
| 曝光时长 | 0.1～15.9 ms | 滑块按 0.1 ms 提交。设备会取近似值，例如请求 10.0 ms，本机回读 9.7 ms。曝光曲线显示随帧取得的实际读数。 |
| 增益 | 100～787 | 使用 UVC 原始整数。本机未提供到 dB 或放大倍数的换算关系。 |

本机的缩放、旋转、亮度、对比度、背光补偿、色相、饱和度、锐度、白平衡、自动色相和电源频率均未观察到写入值生效。Gamma 无可用读数。扩展单元 4 的选择器含义未知。[UVC 协议说明](https://github.com/sean9061/xreal-air2ultra-camera/blob/main/docs/PROTOCOL.md#uvc-controls-video-control-interface-3)

## 2. 录制文件与字段

本文示例均取自本地录制的 `data/first_capture/`，该目录未纳入 Git 版本控制。这次录制包含 379 张单眼帧，其中 189 对成功配对，另有 6,389 条 IMU 样本。`mag.csv` 单独保存 2,608 条新磁场观测（约 408 Hz）。下表的路径均相对于该目录。

| 文件 | 由什么生成 | 读取方式 |
| --- | --- | --- |
| `cam0/*.pgm`、`cam1/*.pgm` | 按眼别把解扰后的像素放入原厂标定对应的图像坐标，保存为摆正的单眼灰度图。 | 二进制 PGM（P5），头部为 `P5\n480 640\n255\n`，随后是逐行的灰度像素。文件名为 **`<timestamp_device_ns>.pgm`**，如 `cam0/133034175563.pgm`。文件名中的数值和 IMU 的采样时间在同一条设备时间轴上。同眼时间戳重复时依次加 `_2`、`_3`，以 `frames.csv.filename` 为准。 |
| `telemetry.bin` | 每个已保存帧的 640 字节原始遥测 | 按 `frames.csv.telemetry_offset` 定位后读 640 字节。两眼共用此文件。 |
| `imu_reports.bin` | 每条有效采样的原始 HID 报告 | 用 `imu.csv` 或 `mag.csv` 的 `raw_offset` 和 `raw_bytes` 读取同一份报告。 |
| `frames.csv` | 录制时为每张单眼图像写一行 | 图像路径、遥测偏移、设备及 Mac 时间，以及曝光时长。 |
| `imu.csv` | 录制时为每条实测 IMU 写一行 | 设备及 Mac 时间、角速度、加速度、温度和原始报告索引。 |
| `mag.csv` | 每次设备标记有效的新磁场观测写一行 | 报告时间、三轴磁场（µT）和原始报告索引。 |
| `pairs.csv` | 采集器在线匹配同一序号的两眼 | 每个完整双目对一行，按两个行索引直接从 `frames.csv` 取左右帧。单眼帧仍可单独读取。 |
| `factory_calibration.json` | 设备原厂标定 | 读取成功才写入。保留厂商模型、参数、命名和坐标约定。 |
| `device.txt` | 停止录制时的设备与通道状态摘要 | 每行一个 `键 = 值`，包含设备信息、会话曝光控制快照和写盘错误。 |

### 时间戳命名与时钟域

时间戳按 **事件或用途 + 时钟域 + 单位** 命名。一次连续录制中，两个有效时间戳只要有相同的完整时钟域后缀，就可以直接相减，结果以 ns 表示。前缀说明相减的是哪两个事件。比较图像、惯性测量和磁场观测时，使用三张表同名的 `timestamp_device_ns` 列。

| 时间戳后缀 | 时间轴与适用范围 | 哪些列可以比较 |
| --- | --- | --- |
| `_device_ns` | 同一副眼镜、同一次设备运行的共同时间轴 | `frames.csv.timestamp_device_ns` 记录帧标记，`imu.csv.timestamp_device_ns` 记录 IMU 采样，`mag.csv.timestamp_device_ns` 取自承载磁场观测的同一份 HID 报告。双目表在同名字段前加 `cam0_` 或 `cam1_`。每一行均有有效的设备时间，可从首行直接比较。 |
| `_host_ns` | 同一台 Mac、同一次系统启动的单调时钟 | 两路的 `arrival_host_ns` 表示送达时间。相机的 `pts_host_ns` 是 PTS 的主机时钟表示，两路的 `estimated_host_ns` 是拟合值。单位和时间原点一致，记录的事件和估计误差各有区别。 |
| `_avsession_ns` | 当前 AVFoundation 采集会话的时钟 | `pts_avsession_ns` 是视频 PTS。同一 PTS 换算到 Mac 单调时钟后写入 `pts_host_ns`。 |

单独看 `_ns` 只能判断单位。`exposure_duration_ns` 是一段时长。`raw_counter_u40_ns` 是随帧传来的 40 位相机计数，每 1,099.511627776 秒回绕一次。核对遥测的低四个字节时，取 `raw_counter_u40_ns & 0xffffffff` 即可得到低 32 位。

### `frames.csv` · 每行一张单眼图像

| 列名 | 来源、定义和单位 |
| --- | --- |
| `eye` | 遥测眼别。0 为左眼（`cam0/`），1 为右眼（`cam1/`）。 |
| `seq` | 遥测里的 16 位双目对序号。长录制中会重复，结合时间定位。 |
| `pts_avsession_ns` | AVFoundation 的帧呈现时间戳（PTS），单位 ns，属于采集会话时钟。 |
| `pts_host_ns` | 将上述 PTS 换算到 Mac 单调时钟后的 ns。 |
| `arrival_host_ns` | Mac 执行视频回调时记录的单调时钟，单位 ns，可用于分析送达延迟。 |
| `estimated_host_ns` | 相机计数经在线时钟拟合得到的 Mac 时间估计，单位 ns。 |
| `filename` | 相对于录制目录的实际 PGM 路径。 |
| `telemetry_offset` | 遥测行在 `telemetry.bin` 中的起始字节偏移，首条从 0 开始。 |
| `raw_counter_u40_ns` | 遥测行直接解码的低 40 位相机计数，单位 ns。 |
| `timestamp_device_ns` | 帧遥测给出的完整设备时刻，通过时钟校验后写入，单位 ns，可直接和 `imu.csv.timestamp_device_ns` 相减。每张 PGM 以此值命名。 |
| `exposure_duration_ns` | 曝光时长，单位 ns。有效值为正整数，读取失败或读数无效时为 `-1`。 |

缺失的 PTS 和尚未就绪的主机拟合以空单元格表示。计算相邻帧间隔或对齐图像与 IMU，均使用 `timestamp_device_ns`。

### `imu.csv` · 每行一条惯性测量

| 列名 | 来源、定义和单位 |
| --- | --- |
| `timestamp_device_ns` | 报告字节 4～11 中的设备采样时间，ns。 |
| `arrival_host_ns` | macOS 对 HID 输入标记的主机单调时间，ns。系统未给时间时取回调时刻。 |
| `estimated_host_ns` | 用设备时间拟合估计的 Mac 时间，ns，拟合尚未就绪时留空。 |
| `gx_rad_s`、`gy_rad_s`、`gz_rad_s` | 分别为传感器 X、Y、Z 轴实测角速度，rad/s。 |
| `ax_m_s2`、`ay_m_s2`、`az_m_s2` | 分别为传感器 X、Y、Z 轴实测加速度，m/s²。 |
| `temperature_c` | 报告温度读数换算为 °C。 |
| `raw_offset` | 此报告在 `imu_reports.bin` 中的起始偏移，字节。 |
| `raw_bytes` | 此报告实际写入的字节数。 |

### `mag.csv` · 每行一条新的磁场观测

设备标记新观测（`p[62] == 1`）、报告字段完整且换算分母大于零时，`mag.csv` 写入一行。连续两条新观测可以有相同的数值。没有有效观测的会话只含表头。

| 列名 | 来源、定义和单位 |
| --- | --- |
| `timestamp_device_ns` | 承载这次观测的 HID 报告的设备时间，ns，与对应的 `imu.csv` 行相同。磁力计的独立采样时刻未知。 |
| `arrival_host_ns` | 同一报告到达 Mac 的单调时间，ns。 |
| `estimated_host_ns` | 报告设备时间经 IMU 时钟拟合得到的 Mac 时间，ns。拟合尚未就绪时留空。 |
| `mx_uT`、`my_uT`、`mz_uT` | 磁力计 X、Y、Z 轴的磁场分量，单位 µT。数值按报告轴序换算，未应用原厂旋转、硬铁或软铁校正。 |
| `raw_offset`、`raw_bytes` | 该报告在 `imu_reports.bin` 的起始字节偏移及长度。与对应的 `imu.csv` 行一致。 |

以下示例读取第一条磁场观测的设备时间和三轴分量。

```python
import csv
from pathlib import Path

d = Path("data/first_capture")
with (d / "mag.csv").open() as f:
    row = next(csv.DictReader(f))
field_uT = tuple(float(row[k]) for k in ("mx_uT", "my_uT", "mz_uT"))
print(row["timestamp_device_ns"], field_uT)  # 131702426479 (12.9882812, -84.6679688, -113.085938)
```

### `pairs.csv` · 每行一个完整双目对

做双目标定或计算视差时，按 `pairs.csv` 的两个索引直接取左右帧。**索引从 0 开始，按同一录制目录中 `frames.csv` 的原始数据行顺序计数，表头不计入。** 两眼共用行号，右眼可能排在左眼前面，中间也可能有其他帧。请先按索引取行，再做排序或筛选。

| 列名 | 含义 |
| --- | --- |
| `cam0_frame_index` | 左眼在 `frames.csv` 中的数据行索引。 |
| `cam1_frame_index` | 右眼在 `frames.csv` 中的数据行索引。 |
| `cam0_timestamp_device_ns`、`cam1_timestamp_device_ns` | 分别等于所指左、右帧的 `timestamp_device_ns`，可用来核验索引或计算两眼的时间差。 |

在 `first_capture` 中，第一对图像的左眼索引为 2、右眼索引为 1。在项目根目录运行下面的代码，即可读出这两张图像的路径。每帧的 `seq`、曝光时长和其他字段也可以从同一行读取。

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

### `factory_calibration.json` 与 `device.txt`

| 标定分组 | 本机样例中的字段与解释 |
| --- | --- |
| `SLAM_camera.device_1/2` | `camera_model=fisheye624`，`resolution` 为宽、高，`fc` 为焦距、`cc` 为主点（像素），`kc` 为模型畸变系数。`imu_p_cam` 为平移（m），`imu_q_cam` 按厂商 JPL 顺序 `qx,qy,qz,qw`。两相机中心间距约 137.31 mm。原文另有 `rolling_shutter_time`，两眼均为 0。本机的左眼 `cam0` 对应 `device_1`，右眼 `cam1` 对应 `device_2`。 |
| `IMU.device_1` | 包含加速度计与陀螺仪的偏置、比例、不正交参数、温度项、重力敏感项、`imu_intrinsics` 和 `imu_noises`。磁力计标定包括 `mag_bias`（偏置）、`scale_mag`（比例）、`skew_mag`（轴间不正交参数）和 `gyro_q_mag`（厂商定义的相对姿态）。 |
| 其余顶层键 | `RGB_camera` 为 RGB 相机配置，`display` 和 `display_distortion` 为双屏几何及畸变，`FSN`、`glasses_version`、`last_modified_time` 为设备与标定标识。实际字段随设备而异。 |

`device.txt` 的 `record_start_device_ns` 和 `record_start_host_ns` 分别为首个录制帧的设备时间及回调主机时间。此后的帧和 IMU 都须同时满足这两个起点。首帧可能早于第一条保存的 IMU，跨起点的双目对只保留符合边界的单眼图。USB/HID、AVFoundation、型号、序列号、静态 ID 和 MCU/DP/DSP 固件字段描述设备与连接。`Brightness level` 和 `Display mode` 是显示控制。`Camera`、`IMU`、`Calibration` 为通道状态，`Recording error` 为空表示录制器未报告写盘错误。`PGM orientation` 记录图像方向和标定编号。`UVC AE mode` 与 `UVC gain` 分别是最近一次设置快照中的曝光模式和增益。`UVC exposure current/minimum/maximum/default (100 us)` 分别为查询时的当前值、最小值、最大值和默认值，原始单位 100 µs。`uvc_exposure_read_host_ns` 记录读取当前值后的 Mac 单调时间。设备或查询不可用时记录状态文字。

## 3. 帧时间戳、IMU 时间与曝光

### 图像与 IMU 的共同设备时间

相机遥测的前 8 字节和 IMU 报告的字节 4～11 都直接提供 64 位设备时间，单位 ns。把两者分别按小端读出，即可在同一时间轴上比较。`raw_counter_u40_ns` 是相机设备时间的低 40 位。

程序在开始录制前用近期 IMU 核验这个时间。视频 `pts_host_ns` 与最近一条 IMU 的 `arrival_host_ns` 相差小于 250 ms 时，把这个有符号时间差加到 IMU 设备时间，粗估视频时刻。相机给出的完整设备时间与粗估值相差小于 120 ms 才通过。Mac 时间用于校验，文件中保存眼镜给出的纳秒值。参考短暂缺失时可依据已确认的计数连续性继续录制。遇到长间断或冲突时，等待再次确认。若 IMU 时钟倒退或已确认的周期对应关系改变，录制器停止写入，原因见 `device.txt` 的 `Recording error`。

**时间对齐示例。** `seq=42` 的左眼帧标记为 133,034,175,563 ns，对应 `cam0/133034175563.pgm`。下表按设备时间排列这对图像与相邻的两条 IMU 样本。

| 事件 | `timestamp_device_ns`（ns） | 相对左眼帧标记 |
| --- | ---: | ---: |
| 前一条 IMU 采样 | 133,033,424,979 | −750.584 µs |
| 左眼帧标记（cam0） | 133,034,175,563 | 0 |
| 右眼帧标记（cam1） | 133,034,191,896 | +16.333 µs |
| 后一条 IMU 采样 | 133,034,423,979 | +248.416 µs |

示例中，前一条 IMU 样本比左眼帧早 750.584 µs，后一条晚 248.416 µs。两眼共享 `seq`，右眼帧标记比左眼晚 16.333 µs。

### 曝光时长与帧标记

Mac 收到一张单眼图像后，在该帧的 AVFoundation 回调内完成图像解码，随即读取帧附件中的 EXIF 曝光时长。附件缺失或无效时，采集器在同一次回调内查询 UVC 当前曝光设置，再将帧交给录制器。自动曝光可能在图像曝光与查询之间改变，因此控制读数只能反映查询时的设置。用户操作占用 UVC 接口且帧附件缺失时，该帧的曝光时长记为 `-1`。有效时长以 ns 写入 `frames.csv.exposure_duration_ns`，未取得有效值时写 `-1`。[相机回调](src/camera.mm) · [曝光读取](src/exposure.mm)

**帧标记与曝光的关系。** 根据相机–IMU 同步标定，`frames.csv` 中每张单眼帧的 `timestamp_device_ns` 标记该眼传感器**整帧开始曝光**的设备时刻。两眼均使用全局快门，同一传感器的所有像素同时开始、同时结束曝光。记帧标记为 `T`，有效的 `exposure_duration_ns` 为 `E`，则整帧的曝光中点为 `T + E/2`，结束时刻为 `T + E`。

![整帧曝光时间轴：first_capture 左眼第 42 号帧的所有像素在帧标记 T 同时开始曝光，2 ms 后到达中点，4 ms 后同时结束曝光](docs/exposure-timeline.svg)

**相机与 IMU 的标定偏移。** 在上述曝光起点约定下，本机标定得到的 `offset_video_imu` 约为 **−1.117089 ms**。左右目转换默认都在 `config.json` 中写入 `"offset_video_imu": -1117089`（ns）。`sensor_data.csv` 保存各传感器原始的 `timestamp_device_ns`。EIS 读取后，将该偏移加到每条 IMU 时间戳上，即将 IMU 采样时刻前移 1,117,089 ns，再与图像曝光中点对齐。[转换脚本](scripts/convert_to_autosync2.py)

## 4. 从原始字节读取设备时间

在项目根目录运行以下示例，从 `telemetry.bin` 读取一张左眼图的设备时间，再从 `imu_reports.bin` 读取它之前最近一条惯性样本的设备时间。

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

双目解扰、IMU 和标定读取参考了社区驱动。本文的遥测偏移均对应本机 AVFoundation 原生 YUY2 输出的字节顺序。[myXreal](https://github.com/mazeasdamien/myXreal) · [macOS 相机协议](https://github.com/sean9061/xreal-air2ultra-camera/blob/main/docs/PROTOCOL.md) · [ar-drivers-rs](https://github.com/badicsalex/ar-drivers-rs/blob/master/src/nreal_air.rs) · [XRealDesk](https://github.com/PlunderStruck/XRealDesk) · [Apple 采集会话时钟](https://developer.apple.com/documentation/avfoundation/avcapturesession/synchronizationclock)

## 联系方式

Hanjie Luo [luohanjie@gmail.com](mailto:luohanjie@gmail.com)
