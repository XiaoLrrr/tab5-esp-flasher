# M5Stack Tab5 ESP32 Offline Flasher

基于 **M5Stack Tab5 (`ESP32-P4` + `ESP32-C6`)** 与 **ESP-IDF v6.1** 打造的独立离线 ESP32 全系列烧录 & 固件提取工作台。插上即可烧录或读取克隆，支持 **Smart 智能分区表读取固件（8 路流水线加速 + `[DUMP]` 专属标签）**、**USB-C 有线直传固件（~450 KB/s）**、**Wi-Fi 热点网页上传**、**中文文件名显示**、**插入自动烧录（防循环）**、**实时串口监视器**，以及 **INA226 电流/剩余续航预估与 Tab5 充电控制**。

---

## 核心特性

### 1. USB-A Host 直插烧录（内置 5V VBUS 供电与断电重启）
- 自动识别插入 Tab5 USB-A 口的目标板：
  - **Espressif 原生 USB-Serial/JTAG** (`0x303A:0x1001` — ESP32-S3 / C3 / C6 / H2 / P4 / C5，自动兼容多接口)
  - **Silicon Labs CP210x** (`0x10C4:*` — CP2102 / CP2104 / CP2105)
  - **WCH CH340 / CH341 / CH343 / CH9102** (`0x1A86:*`)
  - **FTDI FT232 / FT231X** (`0x0403:*`)
  - **通用 USB CDC-ACM**
- 基于乐鑫官方 `espressif/esp-serial-flasher v2.2`，**Stub Loader 优先**（失败自动回退 ROM），烧录前整段固件先预加载进 Tab5 32 MB PSRAM，消除 SD 卡读写干扰。
- 自动识别目标芯片型号、Revision、Flash 容量、MAC 地址，支持 MD5 校验与烧录后自动复位。
- **防循环 Auto-Flash**：插入新板自动烧录；烧录完成目标板复位重枚举时自动锁定并切回串口日志，**物理拔掉 ≥1.5 秒**后插下一块板才触发下一次烧录。
- **一键读取/克隆目标板固件到 SD 卡（`Read`）**：
  - **Smart 智能模式（默认）**：自动解析 `0x8000` 分区表并按 `0xE9` 镜像头精准计算 App 真实长度，跳过末尾空白 Flash，数秒读出完整可开机固件（也支持 `1M / 2M / 4M / 8M / Full` 及 `Trim 0xFF Tail`）。
  - **单命令 8 路流水线 Stub 读取 + 2 KB 预读缓存 + MD5 校验**：默认 `921600`（支持 `1500k`），UART 实测满速 ~80+ KB/s，原生 USB-JTAG 更可破 200 KB/s。
  - **专属 `[DUMP]` 标签**：自动保存为 `/sdcard/firmware/[DUMP]_<芯片>_<MAC后4位>_<大小>_0x<偏移>.bin`（重名自动递增编号），在 Tab5 固件库、USB-C 网页工具与 Wi-Fi 网页均以紫色 `[DUMP]` 标签高亮显示，点选即可直接回烧克隆到下一块板子。
- 一键 **VBUS 5V 开关** & **Power Cycle 断电重启**（通过板载 `PI4IOE5V6408-2` 控制 `USB5V_EN`）。

### 2. 双存储固件管理 + 完整中文文件名支持
- 优先使用 **microSD 卡**（`/sdcard/firmware/`、`/sdcard/`），无卡自动回退到 **11 MB 内部 FAT 分区**（`/internal/firmware/`）。
- 启用 FatFs CP936 + UTF-8 API，并内置 **18px / 14px 全量 GB2312 LVGL 9 中文字库**，中文固件名清晰无乱码。
- 支持三种固件格式：
  - **单个 `.bin` 镜像**：自动从文件名识别偏移（如 `_0x0.bin` / `_0x10000.bin`），也可在界面一键切换 `0x0` / `0x1000` / `0x10000`。
  - **ESP-IDF 多段文件夹**：直接拷贝含 `flasher_args.json` + 各 `.bin` 的目录，自动解析全部分区偏移。
  - **自定义 `manifest.json` 文件夹**：`{"chip":"esp32s3","segments":[{"offset":"0x0","file":"app.bin"}]}`。
- 每次烧录自动追加记录到 `flash_log.csv`（时间、固件名、芯片、MAC、PASS/FAIL、耗时）。

### 3. 双通道固件导入（USB-C 有线直传 + Wi-Fi 热点上传）
- **USB-C 有线直传（推荐，电脑不断网，实测 ~450 KB/s）**：
  - 使用自定义二进制分帧协议 `T5UP`（逐帧 CRC32 + 全文件 ROM CRC32 校验 + PSRAM 暂存后落盘）。
  - Windows 一键工具位于 `tools/`：
    - `tools/Tab5_USB_Web_Uploader.bat`：启动本地浏览器工作台（`http://127.0.0.1:8788`），支持拖拽上传、实时进度条与速率、自动重连、在线管理/删除固件。
    - `tools/Drag_to_Upload_Tab5.bat`：把 `.bin` 文件或 ESP-IDF `build` 目录直接拖到图标上即可上传。
    - `tools/tab5_push.py`：跨平台命令行工具（`--web` / `--list` / `--delete` / 上传单文件或整个 `build` 目录）。
- **Wi-Fi Direct SoftAP 上传（免数据线 / 手机也能传）**：
  - 板载 ESP32-C6 开机自动拉起热点（`SSID: Tab5-Flasher` / `密码: 12345678` / `http://192.168.4.1`），点顶栏可显示 Wi-Fi 二维码或随时开关。
  - 64 KB 分片上传 + 自动重试 + PSRAM 暂存后一次性写入。

### 4. 1280×720 触控工作台 UI + 电源/充电管理
- 左侧固件库（滑动选择原地高亮不回弹）+ 右上目标状态与开关 + 右中紧凑烧录进度条与 `PASS/FAIL` 计数 + 右下大视野 **Serial Monitor / Flasher Log** 终端。
- **Tab5 电源与充电控制**：
  - 通过 `INA226`（`0x41`，5 mΩ 采样电阻，16 次硬件平均）实时读取电压、充放电电流（`+mA` 充电 / `-mA` 放电）、功率及 2S 锂电 OCV 曲线电量。
  - 顶栏常驻显示电压、电量、实时电流与 **预估剩余工作时间 / 预计充满时间**，并带一键 **`CHG:ON / CHG:OFF`** 充电开关。
  - 点击电量标签弹出 **Power & Charge Control** 面板：支持 `CHG_EN` 充电开关、`Quick Charge (Wall Only)` 快充开关以及电池容量选择（`2000 / 2600 / 4400 / 6600 mAh` 适配 NP-F550/F750/F970）。

---

## 目录结构

```text
tab5-esp-flasher/
├── CMakeLists.txt
├── partitions.csv           # 16MB Flash: 5MB factory app + ~11MB internal FAT storage
├── sdkconfig.defaults       # ESP32-P4 rev v1.3 + PSRAM + FatFs UTF-8/CP936 + ESP-Hosted SDIO
├── main/
│   ├── main.c               # 启动顺序与模块初始化
│   ├── app_state.h          # 共享状态结构与 UI 线程安全回调
│   ├── board_hw.{h,c}       # INA226 电压/电流/续航估算、PI4IOE 充电控制、ES8388 提示音
│   ├── fw_store.{h,c}       # SD/内部 FAT 挂载、固件扫描与 flash_log.csv
│   ├── usb_flasher.{h,c}    # USB-A Host CDC/VCP + esp-serial-flasher + Auto-Flash 状态机
│   ├── usb_upload.{h,c}     # USB-C 直传服务端 (T5UP 二进制协议)
│   ├── wifi_web.{h,c}       # ESP32-C6 SoftAP + 64KB 分片 HTTP 上传服务
│   ├── ui_workbench.{h,c}   # LVGL 9 1280×720 暗色工业风触控界面
│   ├── font_cjk_18.c        # 18px 2bpp 全 GB2312 LVGL 中文字库
│   └── font_cjk_14.c        # 14px 2bpp 全 GB2312 LVGL 中文字库
└── tools/
    ├── tab5_push.py                # USB-C 直传 CLI + 本地网页上传服务
    ├── Tab5_USB_Web_Uploader.bat   # Windows 双击启动网页上传器
    └── Drag_to_Upload_Tab5.bat     # Windows 拖拽文件即传
```

---

## 编译与烧录

### 环境要求
- **硬件**：M5Stack Tab5（ESP32-P4 rev v1.3 + ESP32-C6）
- **SDK**：ESP-IDF `v6.1+`
- **上位机依赖（USB-C 上传工具）**：Python 3.10+ 与 `pyserial`（`pip install pyserial`）

### 编译步骤
> **Windows 提示**：因 `espressif/esp_hosted` 目录路径较深，建议将工程放在短路径（如 `C:\w\t5`）并设置 `IDF_COMPONENT_CACHE_PATH=C:\ec`，避免触发 Windows 260 字符路径限制。

```bash
idf.py set-target esp32p4
idf.py build
idf.py -p COM29 -b 921600 flash
```

### 使用 USB-C 直传固件
```bash
# 安装依赖
pip install pyserial

# 方式 1：启动本地网页上传器（自动打开 http://127.0.0.1:8788）
python tools/tab5_push.py --web

# 方式 2：命令行直接上传单个 .bin 或整个 ESP-IDF build 目录
python tools/tab5_push.py path/to/app.bin
python tools/tab5_push.py path/to/idf_project/build --name my_app

# 查看 Tab5 已有固件
python tools/tab5_push.py --list
```

---

## License

[MIT](LICENSE)
