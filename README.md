# 生物防护抗AI学习系统 — BPNMD-1.54TFT 固件

基于 [xiaozhi-esp32](https://github.com/78/xiaozhi-esp32) 板级框架裁剪的**本地离线噪声掩蔽播放器**。
上电即播放 20–800 Hz 带限随机噪声，不联网、不启动语音助手链路，只用一颗 ESP32-S3 驱动屏幕、按键、喇叭和电池管理。

> 本文档只覆盖本项目的实际用法。上游 xiaozhi 的 MCP、多板卡、大模型接入等内容与本固件无关，已移除。

---

## 0. v1.0.3 更新（2026-12-04）—— 充电 / 电量改为实测拟合

本版目标：不再假设"电池是 500 mAh、充满是 4.18 V"，全部改成从本机数据学。

### 0.1 改了什么

- **容量可配 + 自估计**：`BpnmdPower::capacity_mah()` 的默认值来自 Kconfig
  （`BPNMD_BATTERY_MAH`），可被 NVS（`bpwr/cap`）或运行时 `SetCapacityMah()`
  覆盖；另加 `capacity_est_mah()`，用已学速率把"满→空"折成分钟数再乘模型电流，
  得到"模型 mAh"（真机当前自估 **1007 mAh**，配置值是 500）。
- **充电百分比校正**：插上充电器的瞬间学习"端电压 − 最近静置电压"= IR + 极化，
  记为 `chg_off`（NVS `bbat` v2）；充电中把端电压减去它再查 OCV 曲线，
  不再"一插电就 90%+"。
- **充电速率 + 充满 ETA**：插电期间每 5 分钟存一条采样，用 `ΔmV/Δt` 算 dV/dt，
  `eta = (满电端点 − 当前电压) / 速率`；屏幕显示"正在充电 约N分钟"，
  语音播报"N分钟后充满"。真机实测速率 1.59 → 1.89 mV/min，ETA 189 → 154 min。
- **充满判定**：`(端电压 − 充电偏移) ≥ 满电端点 − 20 mV`，不再写死 4.18 V。
- **没学过的电压桶**：用最近的已学桶按 OCV 斜率比外推（与容量无关），
  不再是"按 500 mAh 的比例瞎猜"。
- 新增自检 **E13**（容量可配/边界）、**E14**（未学桶外推）、**E15**（充电拟合自洽）；
  上电日志固定打印一行 `fit cap_est=… cap_cfg=… chg_off=… rate_chg=… eta_full=…`。

### 0.2 必须知道的边界（这一版的核心说明）

1. **必须有一次完整充放，端点才会收敛。**
   满电端点要"充到 4.2 V 附近并保持约 5 分钟"连续 30 次采样（约 5 分钟）才学；
   空电端点要"放到 3.3 V 附近且静置 ≥60 s"才学。在这之前日志里是 `L00`
   （端点仍用默认 4200/3300 mV），百分比只是"大致"——**不是算法错，是还没有数据**。
   所以：新板/换电池后请走一遍"充满 → 放到自动关机附近 → 静置 1–2 分钟 → 再充满"。
2. **绝对 mAh 测不出来。** 板上没有电流采样电阻，`cap_est` 是"按模型电流折算的
   mAh"，同一块电池在不同负载电流下会给出同一个数。它能回答"这块电池比 500 mAh
   假设大多少"（当前约 2 倍），不能替代库仑计；要真实容量必须加采样电阻/电量计。
3. **充电偏移需要一次插拔。** 开机时充电器已经插着，就没有"插电瞬间"可学
   （日志 `chg_off=0mV`）；拔掉再插一次，会打印
   `charge offset learned: XX mV (this plug YY, rest ZZZZ)`。
4. **充电 ETA 需要约 10 分钟**：至少要两条 5 分钟采样才能算出 dV/dt。
5. **整片 factory 镜像会清 NVS。** `bpnmd-1.54tft-1.0.3-factory.bin` 从 0x0 烧录，
   0x9000 的 NVS 区被填充为 0xFF，学习数据从零开始；只想升级应用请把
   `xiaozhi-1.0.3.bin` 写到 `0x20000`，NVS 保留。
6. **百分比"准"的定义**：它来自 OCV 曲线 + 学习端点 + 充电偏移。平台段
   （3.7–3.9 V）电压每 10 mV 就差几格，任何单节电压法都有 ±3–5% 的固有误差；
   要更好只能加库仑计。

---

## 0. v1.0.4 更新（2026-12-06）

### 0.1 电量显示偏低、充满也显示不准（根因：ADC 未做曲线拟合校准）

- 旧实现用 `raw/4095×3300` 线性换算，而 ESP32-S3 在 12 dB 档的实际转换曲线是弯的。
  实测同一时刻：**线性 3940 mV，eFuse 校准 4168 mV，差 228 mV（5.8%）**，
  于是"4.17 V 满电"被翻译成 71%。
- 现在用 `adc_cali` 曲线拟合校准（失败自动退回线性），日志同时打印
  `vbat=…mV linear=…mV` 便于对照（校准值 - 线性值就是误差）。

### 0.2 充满判定改为"充电平台"（不依赖绝对电压标定）

- 充电中 5 分钟窗口电压不再上升（≤0.5 mV/min，CV 段通常还会微降）
  且接近满电端点 → 判定充满：SoC 锁 100%，并把满电端点学成实测平台电压。
  实测：`full endpoint learned at charge plateau: 4150 mV` →
  `bat=100% soc=100% plateau=1 full=1`。
- 平台判据允许负速率（实测 CV 段 -0.4 mV/min），无效窗口用 `-999` 哨兵区分。

### 0.3 电量百分比改为动态积分

- 静置 ≥2 分钟：电压即 OCV，直接锚定曲线值；
- 充电/放电过程中：`ΔSOC = ΔV × dSOC/dV` 逐采样（10 s）积分，再以
  充电 2%/采样、放电 1%/采样的比例缓慢向 OCV 回拉，避免长期漂移；
- 插拔充电器的瞬间重新锚定，避免把电压跳变当成电量变化；
- 满充锁优先于迟滞，不会把 100% 又拉回去一格。

### 0.4 充满判据统一

`IsFull()`、屏幕"已充满"、语音、5 分钟报告全部改用
`BpnmdBatteryModel::full_detected()`（平台 || 到达满电端点），不再各算一套阈值。

---

## 0. v1.0.2 更新（2026-12-03）

本版只修 bug，不改音色、音量曲线与硬件引脚。

### 0.1 电源键：按住 POWER 9 秒多才开机 / 关机后按 3 秒起不来

- **根因**：开机自检 E2 把 101×21×2 = 4242 组全跑一遍，实测 7.6 s；这段跑在
  `POWER_CONTROL_PIN`（GPIO21）拉高**之前**，用户必须把键按住到 E2 结束（约 8.4 s），
  松手就掉电；关机后按 3 s 不够撑到 8.4 s，就表现为“起不来、要等 6 秒以上”。
- **修复**：GPIO21 在 `app_main()` 第一行就拉高（NVS 初始化之前）；E2 改为
  边界+抽样网格（4242 → 96 组），完整网格用 `-DBPNMD_POWER_SELFTEST_FULL=1` 打开。
- **附带**：长按关机加“开机按住在手”闸门（开机时键已按着不注册长按回调，松手后再注册）；
  关机时先等 POWER 键松开再断电；断电前武装 ext0 唤醒并跑 30 ms 放残余，
  避免“深睡断电不彻底、下一次按不醒”。
- **实测**（同一块板）：GPIO21 拉高 8.37 s → **约 0.2 s**；出声 9.62 s → **2.18 s**；
  启动完成 10.65 s → **2.84 s**。

### 0.2 自检 E7 误报 + 自检污染学习表

- **E7** 原来假设“4230 mV 这个桶是空的、4 mV/min 一定比兜底快”，设备学满 24 个桶后
  两个假设都不成立，于是恒定 FAIL。改为运行时找一段确实没学的 60 mV 区间再喂样本，
  并校验速率 = 4.00 mV/min；真机 `buckets 24->25, rate 4.00`。
- **新发现**：E7/E11 喂的合成样本会留在真实速率表里，凑满 8 条还会写进 NVS。
  已加整表 + 在线样本环的快照/恢复，新增 **E12** 校验（`buckets 24 -> 24 after restore`）。

### 0.3 代码审计修复

- 100 ms 周期工作（振幅条 / 降压试验 / 5 分钟报告）从 `esp_timer` 任务迁到独立任务
  `bpnmd_tick`；按键动作（UI / 播报 / 关机）从回调迁到独立任务 `bpnmd_btn`（队列驱动），
  `esp_timer` 任务只保留 5 ms 按键扫描与 1 s ADC 采样两个极短回调。
- `PowerManager::ReadBatteryAdcData()` 增加递归互斥锁：`RefreshNow()` 现在来自按键任务，
  与 1 s 采样定时器并发操作 `std::vector` 会踩堆。
- ADC 读失败不再 `ESP_ERROR_CHECK` abort 重启，改为保留上次平均值并限流告警。
- `BpnmdPowerLog::Save()` 不再忽略 `nvs_set_blob`/`nvs_commit` 返回值，写失败会打印
  `history save failed`，避免放电历史静默丢失。
- 自检 `E2` 全网格、`power key selftest`、闸门穷举等验证脚本与日志见 `tools/`。

---

## 1. 硬件要求

| 项 | 规格 |
|---|---|
| 主控 | ESP32-S3-WROOM-1 **N16R8**（16 MB Flash + 8 MB Octal PSRAM） |
| 屏幕 | 1.54" TFT 240×240，ST7789，SPI |
| 喇叭 | 8 Ω 1 W，I2S 数字功放（MAX98357A 类） |
| 电池 | 500 mAh 锂电 + 充电检测（GPIO38） |
| 按键 | BOOT（GPIO0）、VOL+（GPIO40）、VOL−（GPIO39） |
| 连接 | USB-Serial/JTAG（与充电口共用同一个 USB 口） |

引脚定义见 [`main/boards/bpnmd-1.54tft/config.h`](main/boards/bpnmd-1.54tft/config.h)，与 `xingzhi-cube-1.54tft-wifi` 一致。

---

## 2. 环境安装（Windows）

### 2.1 需要的东西

| 组件 | 版本 / 位置 |
|---|---|
| ESP-IDF | **v6.1**（`D:\html\esp32-s3\esp-idf`，5.x 不支持） |
| 工具链 | `D:\html\esp32-s3\espressif-tools`（xtensa-esp-elf 15.2.0 + cmake + ninja） |
| 构建用 Python | `D:\env\lol`（3.13.x） |
| 串口 / 烧录用 Python | `D:\html\esp32-s3\espressif-tools\python_env\idf6.1_py3.13_env\Scripts\python.exe` |

### 2.2 安装步骤

1. 装 [ESP-IDF v6.1](https://github.com/espressif/esp-idf/tree/release/v6.1)（用 `release/v6.1` 分支，不要用 `v6.1` 标签，见上游 #2344）：

```powershell
git clone -b release/v6.1 --recursive https://github.com/espressif/esp-idf.git D:\html\esp32-s3\esp-idf
```

2. 装工具链到独立目录：

```powershell
$env:IDF_TOOLS_PATH="D:\html\esp32-s3\espressif-tools"
$env:IDF_GITHUB_ASSETS="dl.espressif.cn/github_assets"
cd D:\html\esp32-s3\esp-idf
.\install.ps1 esp32s3
```

3. 用国内镜像时（本机已验证）：
   - GitHub 走 `ghproxy.net`
   - 工具链走 `dl.espressif.cn`
   - pip 走阿里云
   - 组件 registry **只能用** `components.espressif.com`（`.cn` 不可用）

4. 构建需要的 Python 依赖（PyYAML、esp-idf-monitor 等）由 `install.ps1` 自动装进 `python_env`。

---

## 3. 构建

每次开新终端都要先导入环境（`export.ps1` 只影响当前进程）：

```powershell
Set-ExecutionPolicy -Scope Process Bypass -Force
$env:PATH="D:\env\lol;D:\env\lol\Scripts;" + $env:PATH
$env:IDF_TOOLS_PATH="D:\html\esp32-s3\espressif-tools"
$env:PYTHONUTF8="1"
$env:CMAKE_BUILD_PARALLEL_LEVEL="2"
$env:SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.defaults.esp32s3;bpnmd_board.defaults"
. D:\html\esp32-s3\esp-idf\export.ps1
cd D:\html\esp32-s3\xiaozhi-esp32
idf.py build
```

成功后应看到：

```
xiaozhi.bin binary size 0x1ee130 bytes. Smallest app partition is 0x3f0000 bytes. 0x201ed0 bytes (51%) free.
Project build complete.
```

- 首次构建会联网拉组件（`managed_components/`），约 5–10 分钟
- 改了 `main/bpnmd/bpnmd_dsp.c` 这类文件后若发现行为没变，删 `build\esp-idf\main\CMakeFiles\__idf_main.dir\bpnmd` 强制重编（ccache 有时会留住旧 obj）

---

## 4. 烧录

### 4.1 一条命令

```powershell
idf.py -p COM3 flash
```

输出最后应有 `Hash of data verified.` 和 `Hard resetting via RTS pin...`。

### 4.2 只烧 app（不重烧 assets）

改了 C/C++ 代码时：

```powershell
idf.py -p COM3 app-flash
```

改了字体/音色/资源、assets.bin 变大时才需要整包 `flash`。

### 4.3 端口被占用怎么办

`PermissionError(13, '拒绝访问')` 或 `Could not open COM3, the port is busy` —— 先关掉正在抓串口的窗口（`idf.py monitor`、`serial_tail.py`、串口助手都算），再重试。

### 4.4 看日志

```powershell
idf.py -p COM3 monitor
```

退出按 `Ctrl+]`。不确定波特率时用 115200（USB-Serial/JTAG 实际不受波特率影响）。

---

## 5. 使用说明

### 5.1 上电

- 自动开始播放低频噪声（默认音量 **10%**）
- 屏幕默认熄灭省电，**3 秒**无操作自动熄灭

### 5.2 按键

| 操作 | 效果 |
|---|---|
| **单击 BOOT** | 亮屏，显示电量 / 音量 / 剩余续航（**不出声**） |
| **3 秒内连按两次 BOOT** | 亮屏 + 语音播报“电量N，可用X小时Y分”（播报时噪声淡出，播完自动恢复） |
| **长按 BOOT 3 秒** | 关机（拉低 GPIO21，进入 deep sleep） |
| **VOL+ / VOL−** | 音量 ±5%，屏幕同步显示 |

- 双击播报从按下到出声约 **3 秒**（TTS 现场合成，80 MHz 下约 0.9× 实时）
- 播报中再按 BOOT 会被忽略，不会叠播

### 5.3 电池显示

电量百分比来自**自学习模型**，不是写死的表：

- 换电池不用改代码：充放几个循环后满电/放空端点会自动收敛到新电芯
- 充电中锁定 100%，掉到 `满电 − 60 mV` 才解除（模拟手机“补电不掉格”）
- 充电中不估算续航，屏幕显示“正在充电”
- 精度约 ±5%（平台段），因为板上没有电流采样电阻

### 5.4 电池校准建议

新板或换电池后，走一遍完整循环让模型收敛：

1. 充满电（插 USB 放 2–4 小时）
2. 拔电用到自动关机附近（3.3–3.4 V）
3. 静置 1–2 分钟（让电压回稳，触发放空端点学习）
4. 再充满

跑完一次，串口会打出 `model saved: full=41xx empty=33xx`，NVS 里就记住这块电芯了。

---

## 6. 串口日志解读

正常运行时日志很稀疏（10 分钟约 12 行）：

```
I (1458) BpnmdApp: workpoint: out_sr=24000 dsp_sr=4000 up=6x
I (2018) BpnmdTts: ready (voice 16000 Hz -> 8000 Hz pcm -> 4000 Hz mix, speed=1, 80000 samples)
I (2058) BpnmdApp: power: bat=94% chg=1 dis=0, display=1, default volume=10%
I (2078) BpnmdApp: heap: internal free 224 KB, PSRAM free 1428 KB, min internal 125 KB
I (61478) BpnmdService: dsp 11.33 ms/block, wall 13.49 ms/block (budget 20.00 ms @ 24000Hz), 56.6% of realtime, frames=480, rms -28.9 dBFS, peak -20.4 dBFS
I (301941) BpnmdApp: pwr bat=94% 4143mV chg=1 dis=0 vol=10% screen=0 est=-1min model=4184/3300mV L10
```

| 关键字 | 含义 |
|---|---|
| `workpoint` | 输出率 / DSP 率 / 上采样倍数 |
| `dsp ... ms/block` | 每块 DSP 耗时与实时占比，>100% 就是过载 |
| `rms / peak dBFS` | 输出电平，满幅为 0 dBFS |
| `pwr ... est=-1min` | 充电中不估算续航 |
| `model=4184/3300mV L10` | 学到的满电/放空端点，`L10` = 满电已学、放空未学 |
| `BpnmdBattery: model saved` | 端点学习写入 NVS |
| `charger plugged / unplugged` | 充电器插拔 |
| `BpnmdPowerLog: history: N record(s)` | 上电或插回充电器时补打的放电历史 |

**拔电后日志去哪了**：本板只有一个 USB 口，拔掉充电器串口就断了。放电数据会写进 NVS（环形 32 条），**插回 USB 后自动整段打印**：

```
I (1268) BpnmdBoard: charger plugged
I (1268) BpnmdPowerLog: history: 4 record(s), oldest first
I (1268) BpnmdPowerLog:   t=0s   v=4163mV 100% chg=1
I (1268) BpnmdPowerLog:   t=301s v=4090mV 89%  chg=0
```

### 6.1 长时间抓日志（自动截断）

`tools/serial_tail.py` 会把串口写进文件，超过 64 KB 只保留最近 32 KB，不会撑爆磁盘：

```powershell
# 用 ESP-IDF 自带的 Python（已装 pyserial）
D:\html\esp32-s3\espressif-tools\python_env\idf6.1_py3.13_env\Scripts\python.exe ^
  tools\serial_tail.py COM3
```

按 `Ctrl+C` 停止。停止后端口才会释放，否则 `idf.py flash` 会报 `could not open port 'COM3'`。

### 6.2 其他验证脚本

| 脚本 | 用途 |
|---|---|
| `tools/serial_tail.py` | 长时抓日志 + 文件自动截断 |
| `tools/reset_read.py` | 复位后读指定时长的日志（按关键词过滤） |
| `tools/audit_spectrum.py` | 复算 20–800 Hz 带限频响与能量分布（依赖同目录 `bpnmd_ref.py`） |
| `tools/battery_model_check.py` | 电池自学习模型 19 项穷举验证（与本固件 C 实现逐行对应） |
| `tools/glyph_check.py` | 核对字号字库是否覆盖 UI 与播报用到的全部汉字 |
| `tools/check_c.py` | C/C++ 括号与注释平衡快速检查 |

---

## 7. 目录结构

```
main/
├── bpnmd/                        ← 本项目核心（不依赖 Application）
│   ├── bpnmd_dsp.c/.h            噪声生成（混沌 + 4 阶 Butterworth 带限）
│   ├── bpnmd_service.cc/.h       音频任务、上采样、音量、TTS 混音
│   ├── bpnmd_tts.cc/.h           esp-tts 封装（合成 → 8 kHz PCM → 播放）
│   ├── bpnmd_battery.cc/.h       电池自学习模型 + NVS
│   ├── bpnmd_power.cc/.h         功耗与续航估算
│   ├── bpnmd_power_log.cc/.h     放电历史环形缓冲（NVS）
│   ├── bpnmd_ui.cc/.h            LVGL 中文界面
│   ├── bpnmd_selftest.cc/.h      逐分支穷举自检（默认关）
│   ├── bpnmd_app.cc              启动入口
│   └── assets/esp_tts_voice_data_xiaole.dat   TTS 音色（打进 assets 分区）
├── boards/bpnmd-1.54tft/         ← 板级：引脚、按键、屏幕、功放、电池 ADC
├── audio/                        ← 上游 codec 抽象（本固件只用 NoAudioCodecSimplex）
├── display/                      ← 上游 LVGL 端口
└── main.cc                       ← CONFIG_BOARD_TYPE_BPNMD_1_54TFT 时进 bpnmd_app_main()

tools/                            ← 主机侧验证与抓日志脚本（不参与构建）
MIGRATION_PLAN.md                 ← 技术档案：架构、音频链路复盘、踩坑记录
```

---

## 8. 故障排查

| 现象 | 排查顺序 |
|---|---|
| 完全没声音 | ① 看 `workpoint` 是否 dsp_sr=4000/up=6x；② 看 `rms` 是否接近 −120 dBFS；③ 确认 `InitializePowerHold()` 有打印 `power hold pin GPIO21 driven high` |
| 声音很小 | 默认 10%，按 VOL+ 到 60–100%；若 100% 仍小，检查功放 GAIN/SD_MODE 引脚与喇叭腔体 |
| 音调偏低/发闷 | 确认用的是 4 阶 Butterworth 版本（20–800 Hz），旧 SVF 版本只有 350 Hz 带宽 |
| 播报听不清 | 确认 `ready (voice 16000 Hz -> 8000 Hz pcm ..., speed=1)`；speed=2 会明显发快发糊 |
| 播报被截断 | 看缓冲是否 10 s（`80000 samples`），6 s 装不下长句 |
| 双击 BOOT 没反应 | 两次按下间隔必须 <3 s；串口应有 `report: ... speak=1` |
| 电量百分比乱跳 | 属正常（纹波），模型有 2% 迟滞；持续不对就做一次完整充放循环 |
| 编译报 `'BPNMD_DSP_SR' was not declared` | `bpnmd_service.cc` 必须 include 板级 `config.h` |
| 中文变乱码 | 所有源文件必须 UTF-8；用文件编辑工具写，别用 PowerShell 重定向 |

---

## 9. 许可与说明

- 本项目基于 [xiaozhi-esp32](https://github.com/78/xiaozhi-esp32)（MIT License）的板级框架与驱动层改造，遵循同一许可。
- 本固件是一个**低频带限随机噪声掩蔽器**：输出 20–800 Hz、多时间尺度随机变化的噪声，客观指标（频响、能量分布、随机化周期）可复现测量，详见 `MIGRATION_PLAN.md` 第 4 节。
- 「防量子科技远程读取心语」这一功能主张没有可复现的科学证据，本文档不对其有效性作任何断言。
- 若目标是**掩蔽语音/防窃听**，语音可懂度主要在 500–3000 Hz，当前 20–800 Hz 配置对其帮助有限；若目标是**低频掩蔽/助眠**，当前配置是对应的选择。
