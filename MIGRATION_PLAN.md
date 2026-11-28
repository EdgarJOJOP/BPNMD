# BPNMD 生物防护抗AI学习系统 — 板级程序现状

> 最后更新：2026-11-28
> 目标板：ESP32-S3-WROOM-1 **N16R8**（16 MB Flash + 8 MB PSRAM，rev v0.2）
> 屏幕：1.54" TFT 240×240（ST7789，SPI）
> 喇叭：8 Ω 1 W；电池：500 mAh 锂电
> 串口：COM3（USB-Serial/JTAG，与充电口同一个 USB）
> 固件：基于 xiaozhi-esp32 板级框架裁剪，**不启动 Application / WiFi / 语音链路**

---

## 0. 一分钟速览

| 项 | 当前值 | 实测证据 |
|---|---|---|
| CPU 频率 | **80 MHz** | `sdkconfig` / `bpnmd_board.defaults` |
| 输出采样率 | 24000 Hz | `started, out_sr=24000` |
| DSP 内部率 | **4000 Hz**（上采样 **6×**） | `dsp_sr=4000 up=6x` |
| DSP 负载 | **56.6 %**（11.33 ms / 20 ms 预算） | `dsp 11.33 ms/block, 56.6% of realtime` |
| 输出电平（10% 音量） | rms −28.9 dBFS，peak −20.4 dBFS | 同上 |
| 默认音量 / 步进 | **10 %** / **5 %** | `master_volume_{0.10f}`、`+5` |
| 频带 | **20–800 Hz**（4 阶 Butterworth，800 Hz −3 dB） | `audit_spectrum.py` |
| 随机源 | `esp_random()` 播种 + sfc32 逐样本推进 | `bpnmd_init()` |
| 播报 | esp-tts 小乐音色，8 kHz PCM，合成后播放 | `synth ... @8000 Hz` |
| 电池 | 自学习 OCV 模型 + NVS 持久化 | `model saved: full=4184 empty=3300` |
| app 分区占用 | 2.09 MB / 4.03 MB（51 % 空闲） | `xiaozhi.bin binary size` |
| assets 分区占用 | 4.31 MB / 8 MB | `generated_assets.bin` |

**已完成**：音频链路修复、中文字体、TTS 播报、双击/长按交互、电池自学习模型、日志节流、80 MHz 降频、Kconfig 清理（183 → 2 个板型）。

**未做**：电流计库仑计数（硬件缺失）、语音频带扩展到 3 kHz（受 4 kHz DSP 的 2 kHz 奈奎斯特限制）。

---

## 1. 硬件与引脚

| 功能 | GPIO | 说明 |
|---|---|---|
| I2S 输出 BCLK / LRCK / DOUT | 15 / 16 / 7 | 直驱 I2S 数字功放（MAX98357A 类） |
| I2S 输入 SCK / WS / DIN | 5 / 4 / 6 | 数字麦克风（本固件未启用） |
| LCD SDA / SCL / DC / CS / RES / BL | 10 / 9 / 8 / 14 / 18 / 13 | ST7789，SPI3，80 MHz |
| BOOT | 0 | 单击=亮屏显示，双击（3 s 内两次）=播报，长按 3 s=关机 |
| VOL+ / VOL− | 40 / 39 | 每次 ±5 % |
| 充电检测 | 38 | 高=充电中 |
| 电源/功放保持 | 21 | **上电必须置高**（`InitializePowerHold()`），否则功放关断、只剩漏音 |

> `GPIO18` 启动时会出现 `gpio: conflict found for GPIO[18]`，来自共用 LCD RES，属已知噪声。

---

## 2. 分区与镜像布局

`partitions/v2/16m.csv`：

| 名称 | 类型 | 偏移 | 大小 |
|---|---|---|---|
| nvs | data/nvs | 0x9000 | 16 KB |
| otadata | data/ota | 0xD000 | 8 KB |
| phy_init | data/phy | 0xF000 | 4 KB |
| ota_0 | app | 0x20000 | 3.94 MB |
| ota_1 | app | — | 3.94 MB |
| assets | data/spiffs | 0x800000 | **8 MB** |

assets 内容（4.31 MB）：
- `font_noto_sans_common_20_4.bin`（1.28 MB，6845 字形，中文 UI）
- `esp_tts_voice_data_xiaole.dat`（2.94 MB，TTS 音色）
- 其余为上游默认表情/图标资源

NVS 里存两类业务数据：

| 命名空间 | 用途 | 大小 |
|---|---|---|
| `bbat` | 电池模型（full/empty 端点 + 学习计数 + CRC） | 20 B |
| `bpwr` | 放电历史环形 32 条 | 272 B |

---

## 3. 音频链路（这是踩坑最多的一节）

### 3.1 最终架构

```
DSP @4000 Hz ──(6× 线性插值)──> 24 kHz int16 mono ──> I2S(32bit, mono, 24 kHz) ──> 功放
        ↑                                                ↑
   80 样本/块（20 ms）                          480 帧/块（20 ms）
```

- 块大小固定 **480 输出帧 = 20 ms**
- DSP 每块只算 **80 个源样本**（4000 / 24000 × 480）
- 上采样比 = `24000 / 4000 = 6`，线性插值频响在 800 Hz 处 −1.16 dB，可接受

### 3.2 为什么输出必须 24 kHz

板上 I2S 功放在 8000 Hz 及以下直出**实测无声**（旧结论）。真正原因见 §10.1：旧 DSP 在低采样率下输出的是直流，不是功放的采样率限制。但 24 kHz 是出厂固件用的值，保留它最稳。

### 3.3 三个曾经把声音吃掉的 bug（已修）

| # | Bug | 后果 | 修法 |
|---|---|---|---|
| 1 | DSP 在 4000 Hz 下 SVF 发散，输出恒定 **+0.95 直流** | 几乎没有交流 → “贴耳才听见” | 换 4 阶 Butterworth（见 §4.3） |
| 2 | 每个输出帧被写了两次（按左右声道），mono 下被当两帧发 | 音调降八度、块时长 40 ms | 1 帧 = 1 个 int16 |
| 3 | `AudioCodec::output_volume_` 默认 70，`Write()` 再乘 `(70/100)²` | 白丢 6.2 dB | `Start()` 里固定 100，音量只留一层 |

修复前后对比（同一串口日志格式）：

```
修复前：dsp 5.54 ms/block, wall 33.17 ms/block, 27.7% of realtime   ← 4 s/100 块
修复后：dsp 11.33 ms/block, wall 13.49 ms/block, 56.6% of realtime  ← 2 s/100 块
```

### 3.4 TTS 混音

- 播报 PCM 存 PSRAM（8 kHz × 10 s = 160 KB）
- 播放时插值到 24 kHz，与噪声**相加**后一起送 I2S
- 切换用 **10 ms 交叉淡化**：噪声 1→0、人声 0→1，播完反向恢复，没有爆音
- 播报期间噪声不完全停止（淡到 0），播完自动恢复

---

## 4. DSP 算法与随机性

### 4.1 随机源（准确描述）

```
esp_random() ×4  ──> sfc32 状态（只在 bpnmd_init() 播种一次）
                        │
                        ├─ 逐样本：4 路混沌映射、位翻转(0.8%)、子带交织
                        ├─ 每 64 样本：频谱包络随机、帧增益抖动、截止频率微抖
                        └─ 每 3000–13000 样本：8 维状态整体重置
```

- **不是逐样本读硬件随机**，而是 sfc32 确定性 PRNG；物理随机性只体现在种子上
- 多时间尺度随机化是真的：每样本 6–10 次 PRNG 调用，每 16 ms 一次参数重随机

### 4.2 频率跟随随机

| 周期 | 随机量 | 范围 |
|---|---|---|
| 每样本 | 混沌映射系数 r0–r3 | 3.6–4.0 |
| 每 64 样本（16 ms） | 低通截止 | 760–800 Hz |
| 每 64 样本 | 频谱包络 `satFcLp` | 400–1600 Hz |
| 每 64 样本 | 帧增益 | 0.78–1.22 |
| 每 3000–13000 样本 | 全部状态 | 相位/能量突变 |

带限边界 20–800 Hz **故意固定**（若也随机，“1–800 Hz”这个规格就不成立）。

### 4.3 带限滤波器（本轮重写）

旧实现是 Chamberlin SVF，用 `f = 2·sin(π·fc/fs)` 调谐，稳定条件 `f·q < 1`。4000 Hz 下 800 Hz 的 `f = 1.176`、`q = 1.414`，乘积 1.66 超稳，必须把 `f` 钳到 0.707 才不发散 —— 代价是等效截止掉到约 **460 Hz**（实测平坦只到 350 Hz，800 Hz 处 −10.5 dB）。

现在换成双线性变换的 **4 阶 Butterworth 低通 + 1 阶高通**，频响与采样率无关：

| 频率 | 旧 SVF（钳制后） | 新 Butterworth |
|---|---|---|
| 100 Hz | −0.2 dB | −0.2 dB |
| 300 Hz | −2.1 dB | **0.0 dB** |
| 500 Hz | −5.7 dB | **0.0 dB** |
| **800 Hz** | **−10.5 dB** | **−3.0 dB** |
| 1200 Hz | −14.9 dB | −22.2 dB |
| 1600 Hz | −17.3 dB | −50.2 dB |
| 白噪声 1–800 Hz 占比 | 90.3 % | **93.3 %** |
| 频谱重心 | 377 Hz | **426 Hz** |

`makeup` 从 4.0 调到 **2.71**，保持与旧版相同的输出电平（板端 rms 仍为 −28.9 dBFS @10 %）。

---

## 5. 语音播报

| 项 | 值 |
|---|---|
| 引擎 | esp-sr `esp_tts_chinese`（libesp_tts_chinese + voice_set_xiaole） |
| 音色数据 | `esp_tts_voice_data_xiaole.dat`（2.94 MB，从 assets 分区 mmap 后拷进 PSRAM） |
| 语速 | `TTS_SPEED = 1` |
| 播放采样率 | **8000 Hz**（16 kHz 源经 3 抽头 FIR 抗混叠后 2:1 抽取） |
| 缓冲 | 10 s（80000 样本，160 KB PSRAM） |
| 文本 | `电量N，可用X小时Y分`（充电中追加“正在充电”，<10 % 追加“请充电”） |
| 时序 | 按下 → 约 3 s 合成 → 出声；播报开始/结束各 10 ms 交叉淡化 |
| 超时保护 | 合成看门狗 20 s，超时释放 4 KB 栈的 TTS 任务 |

> 合成速度约实时的 0.9 倍（80 MHz），所以文本刻意做短。想更快只能把 CPU 临时提到 160 MHz。

---

## 6. 电池与电源管理

### 6.1 自学习模型（`bpnmd_battery.cc`）

没有电流采样电阻，所以不做库仑计数，改为「通用 OCV 曲线 + 端点自学习」：

| 机制 | 规则 |
|---|---|
| 曲线形状 | 15 点归一化 OCV-SOC（3300 mV → 0 %，4200 mV → 100 %） |
| 满电端点 | 充电中且电压进入区间上 15 %，**连续 30 次采样** → `full = EMA(0.2, 观测)` |
| 放空端点 | 未充电、电压进入下 8 %、且**静置 ≥60 s** → `empty = EMA(0.2, 观测)` |
| 静置修正 | 静置 ≥2 min 时按曲线把显示往正确方向拉 1/10 |
| 满充锁 | 充满后锁 100 %，跌到 `full − 60 mV` 才解除（对应“补电不掉格”） |
| 迟滞 | 变化 ≤2 % 且未静置时保持原值 |
| 持久化 | NVS `bbat`，参数变化 ≥5 mV 才写，20 B blob + CRC |

**换电池**：不用改代码，充放几个循环后 `full`/`empty` 会收敛到新电芯的真实端点。
**换设备**：ADC 分压比在 ±5 % 内可被端点学习吸收；超出需改 `power_manager.h` 里唯一的 `* 2.0f` 分压常量（板上无基准电压可反推）。

### 6.2 实测数据

```
I (248)    BpnmdBattery: no saved model, defaults full=4200 empty=3300 mV
I (183598) BpnmdBattery: model saved: full=4184 empty=3300 samples=30
I (302018) BpnmdApp: pwr bat=94% 4122mV chg=1 ... model=4184/3300mV L10
```

拔电放电实测（NVS 历史抓到）：

| 时间 | 电压 | 充电 | 压降 |
|---|---|---|---|
| 0 s | 4163 mV | 是 | — |
| 301 s | 4090 mV | 否 | 73 mV（含去极化） |
| 601 s | 4043 mV | 否 | **47 mV（真实放电）** |

据此把 `BpnmdPower::kSystemBaseMa` 从 30 → **80 mA**（80 MHz + 屏熄 + 10 % 音量），续航估算约 320 min。

### 6.3 日志与历史

| 日志 | 周期 |
|---|---|
| `BpnmdService: dsp ...` | 60 s |
| `BpnmdApp: pwr ...` | 300 s |
| `PowerManager: adc=...` | 电压变化 ≥25 mV |
| 放电历史 | 上电 + 每 5 min 一条，NVS 环形 32 条，插回充电器时整段打印 |

一趟 10 分钟只产出约 12 行日志。

---

## 7. UI

| 元素 | 文案 |
|---|---|
| 标题 | `生物防护抗AI学习系统`（20 px，232 px 宽自动换行） |
| 电量 | `电量 94%` / `电量 94% 充电中` / `电量 94% 电量低，请充电` |
| 音量 | `音量 10%`（初始化占位 10 %） |
| 续航 | `约 5 小时 20 分钟` / `正在充电` |
| 提示 | `长按 POWER 键 3 秒关机` |
| 振幅条 | 100 ms 刷新，仅亮屏时刷新 |
| 熄屏 | 3 s 无操作自动背光归零 |

字体：assets 里的 `font_noto_sans_common_20_4.bin`，通过 `BpnmdUi::ApplyCjkFont()` 直接绑到控件（不走 `Assets::Apply()` 的主题重绑路径，避开 emoji 崩溃）。

---

## 8. 构建与烧录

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
idf.py -p COM3 flash
```

国内镜像：GitHub 走 `ghproxy.net`，工具链走 `dl.espressif.cn`，pip 走阿里云，组件 registry 只能用 `components.espressif.com`。

---

## 9. 验证方法

### 9.1 板载自检（逐分支穷举）

`bpnmd_selftest.cc`，默认关闭（`BPNMD_RUN_SELFTEST`），回归时打开：

- DSP 采样率 8000 / 12000 / 16000 / 24000 / 4000 / 48000：无 NaN、直流 <0.02、crest >3 dB、过零率正常
- 上采样矩阵：源帧数 {80,160,480} × 比值 {1,2,3,4,6,8} × 音量 {0..100} = **108 组合**
- 跨块连续性、非法入参
- 实测结论：`9 checks, 0 failed`

### 9.2 主机侧脚本（不占串口）

| 脚本 | 用途 |
|---|---|
| `D:\kicad\deepseek\bps3\pc_ref\measure_level.py` | 参考 WAV 电平/频谱 |
| `D:\kicad\deepseek\bps3\pc_ref\audit_spectrum.py` | 新旧滤波器频响对比 |
| `D:\kicad\deepseek\bps3\battery_model_check.py` | 电池模型 19 项穷举 |
| `D:\kicad\deepseek\bps3\serial_tail.py` | 串口落盘 + 64 KB 自动截断 |

---

## 10. 已踩坑与结论更正

### 10.1 更正：4 kHz 直出“无声”不是功放的采样率限制

旧文档写“功放/I2S 模拟链路有最低采样率要求，必须 ≥ 24000 Hz”。实测证明真正原因是 **DSP 在 4000 Hz 下 SVF 发散，输出恒定 +0.95V 直流**，功放没有交流可放大。换掉滤波器后 4000 Hz 也能正常出声（本固件当前就跑在 4000 Hz DSP 率上）。

### 10.2 其他坑

| # | 现象 | 根因 / 处置 |
|---|---|---|
| 1 | `Assets::Apply()` 后 `LoadProhibited, EXCVADDR=0x28` 反复重启 | 全路径 Apply 会重建主题、emoji、字体，与已初始化对象冲突；改为 `GetAssetData` + 控件级绑字体 |
| 2 | `SetVolumePercent(60)` 改了不生效 | ccache 陈旧 obj，删 `build\esp-idf\main\CMakeFiles\__idf_main.dir\bpnmd` 重编 |
| 3 | 中文注释被 PowerShell 写成 GBK 乱码 | 一律用文件编辑工具按 UTF-8 写 |
| 4 | `dsp avg 334.0%` 假数据 | 分母硬编码 `512/48000`，改为 `BLOCK*1000/out_sr` |
| 5 | 栈帧 2080 > 1536 编译失败 | 大数组改 `static` |
| 6 | `vTaskDelay(1)` 让出 CPU 后块周期仍偏长 | tick 100 Hz，实际延时 10 ms，块周期日志里能看出来 |
| 7 | 播放 TTS 时噪声被盖住 | 改为“先合成后播放” + 交叉淡化，不再边合成边混音 |
| 8 | 整句播报被截断 | 缓冲 6 s 装不下 6.01 s 音频，改成 10 s |
| 9 | 4.09 V 显示 100 % | 沿用了参照板 ADC 阈值表（2430=3.92 V 即满），改为电压曲线 + 自学习端点 |
| 10 | 拔电后日志收不到 | 单 USB 口拔电即断串口，改用 NVS 环形历史，插回后补打 |

---

## 11. 遗留与未做

| 项 | 说明 |
|---|---|
| 电流计库仑计数 | 板上无采样电阻，只能做电压+端点学习，平台段精度约 ±5 % |
| 语音频带 300–3400 Hz | 4 kHz DSP 的奈奎斯特上限只有 2 kHz；要扩必须 DSP 回 8000 Hz，80 MHz 下实测 112.9 % 过载，需 160 MHz |
| 160 MHz 档 | 若要更低延迟的 TTS 合成（当前约 0.9× 实时），可临时升频 |
| 麦克风链路 | 本固件不启用 I2S 输入，`AUDIO_INPUT_SAMPLE_RATE` 仅保留定义 |
| OTA | 双 OTA 分区保留，但本固件未接入 OTA 流程 |

---

## 12. 关于产品定位的说明

本固件产生的是 **20–800 Hz 带限、多时间尺度随机变化的噪声**，客观指标（频响、能量占比、随机化周期）见 §4，均可复现测量。

「防量子科技远程读取心语」这一功能主张没有可复现的科学证据，本文档不对其有效性作任何断言；固件层面的描述仅限“这是一个低频带限随机噪声掩蔽器”。

若目标是**掩蔽语音/防窃听**，可懂度主要落在 500–3000 Hz，当前 20–800 Hz 的配置对语音掩蔽帮助有限；若目标是**低频掩蔽/助眠**，当前配置是对的选择。两者的参数要求不同，需先明确目标。
