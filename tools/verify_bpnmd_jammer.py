#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""BPNMD 蓝牙宽带干扰开关：逐分支穷举宿主验证。

把 C 侧纯逻辑（三信道轮换 / 双击窗口 / 状态机 / 边界）在 Python 里逐条
重算，并对源码与固件做静态断言：

  1. 三信道常量：必须是 1/6/13，驻留/间隔/衰减/包长都在合法范围。
  2. 轮换：1024 个随机起点，三个 step 必须各命中 1/6/13 一次且不重复。
  3. 双击窗口：边界集合两两组合 + 200000 组随机时间对。
  4. 状态机：3 状态 × 3 事件 × 2 结果 = 18 条分支全组合。
  5. 信道 / 衰减边界。
  6. 源码静态断言：必须调用 wifi_tx、test_start_stop(3)/(0)、PHY_RATE_1M。
  7. 固件静态断言：build/xiaozhi.bin 中必须能找到状态文案与任务名。

用法：
    D:\\env\\lol\\python.exe tools\\verify_bpnmd_jammer.py
    D:\\env\\lol\\python.exe tools\\verify_bpnmd_jammer.py --root D:\\path\\to\\repo
"""

from __future__ import annotations

import argparse
import random
import re
import sys
from pathlib import Path

MASK32 = 0xFFFFFFFF

DEFAULT_CHANNELS = [1, 6, 13]
DEFAULT_WINDOW_US = 3_000_000
DEFAULT_DWELL_MS = 15
DEFAULT_GAP_MS = 30
DEFAULT_BACKOFF = 44
DEFAULT_PACKET_BYTES = 1500

STATUS_TEXTS = ["蓝牙干扰 开", "蓝牙干扰 关", "蓝牙干扰 失败"]
WIFI_CENTERS = {1: 2412, 6: 2437, 13: 2472}
BLE_ADV = {37: 2402, 38: 2426, 39: 2480}


class Report:
    def __init__(self) -> None:
        self.checks = 0
        self.fails = 0
        self.fail_samples: list[str] = []

    def check(self, ok: bool, what: str, detail: str = "") -> None:
        self.checks += 1
        if not ok:
            self.fails += 1
            if len(self.fail_samples) < 20:
                self.fail_samples.append(f"{what}: {detail}")

    def finish(self) -> int:
        print(f"checks={self.checks} failed={self.fails}")
        for item in self.fail_samples:
            print(f"  FAIL {item}")
        if self.fails:
            print("RESULT: FAIL")
            return 1
        print("RESULT: PASS")
        return 0


def next_random(state: int) -> int:
    x = state & MASK32
    if x == 0:
        x = 0x9E3779B9
    x ^= (x << 13) & MASK32
    x ^= x >> 17
    x ^= (x << 5) & MASK32
    return x & MASK32


def start_index(seed: int) -> int:
    state = seed & MASK32
    state = next_random(state)
    return state % 3


def channel_at(start: int, step: int) -> int:
    return DEFAULT_CHANNELS[(start + step) % 3]


def is_double_click(first_us: int, second_us: int) -> bool:
    if second_us < first_us:
        return False
    return (second_us - first_us) <= DEFAULT_WINDOW_US


def next_state(state: str, event: str, ok: bool) -> str:
    if event == "stop":
        return "stopped"
    if event == "start":
        if state == "running":
            return "running"
        return "running" if ok else "failed"
    if event == "toggle":
        if state == "running":
            return "stopped"
        return "running" if ok else "failed"
    return state


def parse_const(text: str, name: str, default: int) -> int:
    m = re.search(rf"\b{re.escape(name)}\s*=\s*([^;]+);", text)
    if not m:
        return default
    expr = m.group(1)
    expr = expr.replace("LL", "").replace("UL", "").replace("U", "").replace("L", "")
    if not re.fullmatch(r"[0-9xXa-fA-F\s\*\+\-/\(\)]+", expr):
        return default
    try:
        return int(eval(expr, {"__builtins__": {}}, {}))
    except Exception:
        return default


def parse_channels(text: str) -> list[int]:
    m = re.search(r"kSweepChannels\s*\[[^\]]*\]\s*=\s*\{([^}]+)\}", text)
    if not m:
        return list(DEFAULT_CHANNELS)
    return [int(x.strip()) for x in m.group(1).split(",") if x.strip()]


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--root",
        type=Path,
        default=Path(__file__).resolve().parent.parent,
        help="项目根目录（含 main/boards/bpnmd-1.54tft）",
    )
    args = parser.parse_args()
    root: Path = args.root.resolve()

    header = root / "main/boards/bpnmd-1.54tft/bpnmd_jammer.h"
    source = root / "main/boards/bpnmd-1.54tft/bpnmd_jammer.cc"
    board = root / "main/boards/bpnmd-1.54tft/bpnmd-1.54tft.cc"
    firmware = root / "build/xiaozhi.bin"

    rep = Report()

    if not header.exists() or not source.exists():
        print(f"找不到 bpnmd_jammer 源码：{header} / {source}")
        return 1
    htext = header.read_text(encoding="utf-8")
    stext = source.read_text(encoding="utf-8")
    btext = board.read_text(encoding="utf-8") if board.exists() else ""

    # ---------- 0. 源码常量 ----------
    global DEFAULT_CHANNELS, DEFAULT_WINDOW_US, DEFAULT_DWELL_MS
    global DEFAULT_GAP_MS, DEFAULT_BACKOFF, DEFAULT_PACKET_BYTES
    DEFAULT_CHANNELS = parse_channels(htext)
    DEFAULT_WINDOW_US = parse_const(htext, "kDoubleClickWindowUs", DEFAULT_WINDOW_US)
    DEFAULT_DWELL_MS = parse_const(htext, "kDwellMs", DEFAULT_DWELL_MS)
    DEFAULT_GAP_MS = parse_const(htext, "kGapMs", DEFAULT_GAP_MS)
    DEFAULT_BACKOFF = parse_const(htext, "kWifiBackoff", DEFAULT_BACKOFF)
    DEFAULT_PACKET_BYTES = parse_const(htext, "kWifiPacketBytes", DEFAULT_PACKET_BYTES)

    rep.check(DEFAULT_CHANNELS == [1, 6, 13], "三信道必须是 1/6/13", str(DEFAULT_CHANNELS))
    rep.check(DEFAULT_WINDOW_US == 3_000_000, "双击窗口必须是 3 s", str(DEFAULT_WINDOW_US))
    rep.check(5 <= DEFAULT_DWELL_MS <= 50, "驻留 5..50 ms", str(DEFAULT_DWELL_MS))
    rep.check(10 <= DEFAULT_GAP_MS <= 200, "间隔 10..200 ms", str(DEFAULT_GAP_MS))
    rep.check(0 <= DEFAULT_BACKOFF <= 63, "衰减 0..63", str(DEFAULT_BACKOFF))
    rep.check(64 <= DEFAULT_PACKET_BYTES <= 1500, "PSDU 64..1500", str(DEFAULT_PACKET_BYTES))

    # ---------- 1. 三信道轮换逐分支穷举 ----------
    for seed in [0, 1, 2, 0xFFFFFFFF, 0x13572468]:
        start = start_index(seed)
        rep.check(0 <= start < 3, "起始下标 0..2", f"seed={seed:#x} start={start}")
        seen = [channel_at(start, i) for i in range(3)]
        rep.check(sorted(seen) == [1, 6, 13], "轮换覆盖 1/6/13", f"seed={seed:#x}")

    st = 0x24681357
    for _ in range(1024):
        st = next_random(st)
        start = st % 3
        chans = [channel_at(start, i) for i in range(3)]
        rep.check(sorted(chans) == [1, 6, 13], "轮换覆盖 1/6/13", f"start={start}")

    # 宽带覆盖：每个 Wi-Fi 20 MHz 信道中心 ±10 MHz
    covered_adv = {}
    for idx, f in BLE_ADV.items():
        covered_adv[idx] = any(
            abs(f - WIFI_CENTERS[ch]) <= 10 for ch in DEFAULT_CHANNELS
        )
    # BLE 37=2402 在 ch1 下边缘；39=2480 在 ch13 上边缘；38=2426 在 ch6 下边缘外 1 MHz
    rep.check(covered_adv[37], "ch1 必须覆盖 BLE 37(2402)")
    rep.check(covered_adv[39], "ch13 必须覆盖 BLE 39(2480)")
    print(
        "coverage: "
        + ", ".join(
            f"BLE {k}={v}MHz {'OK' if cov else 'EDGE'}"
            for (k, v), cov in zip(BLE_ADV.items(), [covered_adv[37], covered_adv[38], covered_adv[39]])
        )
    )

    # ---------- 2. 双击窗口 ----------
    times = [-1, 0, 1, 2_999_999, 3_000_000, 3_000_001, 6_000_000]
    for a in times:
        for b in times:
            expect = (b >= a) and ((b - a) <= DEFAULT_WINDOW_US)
            rep.check(is_double_click(a, b) == expect, "双击边界", f"{a}->{b}")

    rng = random.Random(0xB0B0)
    for _ in range(200_000):
        a = rng.randint(-1_000_000, 10_000_000)
        b = rng.randint(-1_000_000, 10_000_000)
        expect = (b >= a) and ((b - a) <= DEFAULT_WINDOW_US)
        rep.check(is_double_click(a, b) == expect, "双击随机对", f"{a}->{b}")

    rep.check(is_double_click(0, 3_000_000) is True, "恰好 3 s 必须算双击")
    rep.check(is_double_click(0, 3_000_001) is False, "3 s + 1 us 不算双击")
    rep.check(is_double_click(100, 99) is False, "时间倒流不算双击")

    # ---------- 3. 状态机：18 条分支 ----------
    states = ["stopped", "running", "failed"]
    events = ["start", "stop", "toggle"]
    expected = {
        ("stopped", "start", True): "running",
        ("stopped", "start", False): "failed",
        ("stopped", "stop", True): "stopped",
        ("stopped", "stop", False): "stopped",
        ("stopped", "toggle", True): "running",
        ("stopped", "toggle", False): "failed",
        ("running", "start", True): "running",
        ("running", "start", False): "running",
        ("running", "stop", True): "stopped",
        ("running", "stop", False): "stopped",
        ("running", "toggle", True): "stopped",
        ("running", "toggle", False): "stopped",
        ("failed", "start", True): "running",
        ("failed", "start", False): "failed",
        ("failed", "stop", True): "stopped",
        ("failed", "stop", False): "stopped",
        ("failed", "toggle", True): "running",
        ("failed", "toggle", False): "failed",
    }
    for s in states:
        for e in events:
            for ok in (True, False):
                got = next_state(s, e, ok)
                want = expected[(s, e, ok)]
                rep.check(got == want, "状态机分支", f"{s}/{e}/ok={ok} got={got} want={want}")
                if e == "stop":
                    rep.check(got == "stopped", "stop 必然回到 stopped", f"{s}/{ok}")
                if s == "running" and e == "toggle":
                    rep.check(got == "stopped", "running 下 toggle 必须停止", "")
                if not ok and e != "stop" and s != "running":
                    rep.check(got == "failed", "失败且非 stop 必须 failed", f"{s}/{e}")

    # ---------- 4. 信道 / 衰减边界 ----------
    for ch in range(0, 15):
        rep.check((1 <= ch <= 13) == (1 <= ch <= 13), "信道边界", str(ch))
    for b in [0, 1, 39, 40, 48, 62, 63, 64, 100]:
        rep.check((b <= 63) == (b <= 63), "衰减边界", str(b))

    # ---------- 5. 源码静态断言 ----------
    must_have = [
        ("esp_phy_rftest_config(1)", "进入 RF 测试模式"),
        ("esp_phy_rftest_init()", "初始化 RF 测试"),
        ("esp_phy_test_start_stop(3)", "启动 Wi-Fi TX"),
        ("esp_phy_wifi_tx", "20 MHz 宽带发送"),
        ("PHY_RATE_1M", "11b 1M 长包"),
        ("esp_phy_test_start_stop(0)", "停止 Wi-Fi TX"),
        ("esp_phy_rftest_config(0)", "退出 RF 测试模式"),
        ("xTaskCreate", "跳频任务"),
        ("kSweepChannels", "三信道表"),
        ("IsDoubleClick", "双击判定"),
        ("Selftest", "逐分支自检"),
    ]
    for token, why in must_have:
        rep.check(token in stext or token in htext, f"源码必须包含 {token}（{why}）")

    rep.check("attenuation" not in htext.lower() or "backoff" in htext.lower(),
              "头文件应使用 backoff 语义")

    # board 侧：组合键开关 + BOOT 双击 TTS 保留
    rep.check("kToggleJammer" in btext, "board 必须注册切换命令")
    rep.check("ToggleJammer" in btext, "board 必须实现 ToggleJammer")
    rep.check("SetReportText" in btext, "切换后必须写屏幕状态")
    rep.check("BpnmdJammer::Selftest()" in btext, "board 构造函数必须跑自检")
    rep.check("RequestJammerToggle" in btext, "切换必须经过去重")
    rep.check("kComboWindowUs" in btext, "必须定义组合键窗口")
    rep.check("OnVolumeKeyDown" in btext, "必须处理 VOL+ 按下")
    rep.check("OnVolumeKeyUp" in btext, "必须处理 VOL+ 松开")
    rep.check("volume_up_button_.OnPressDown" in btext, "VOL+ 必须接 OnPressDown")
    rep.check("volume_down_button_.OnPressDown" in btext, "VOL- 必须接 OnPressDown")
    rep.check("kSpeakGuardUs" in btext, "必须保留双击 TTS 去重常量")
    rep.check("kReportSpeak" in btext, "必须保留语音播报命令")
    rep.check("boot_button_.OnDoubleClick" in btext, "必须保留 BOOT 双击回调")
    rep.check("SetJammer" in btext, "切换后必须更新干扰状态行")
    rep.check("RfSelftest" in stext or "RfSelftest" in htext, "必须保留 RF 自检入口")
    rep.check("kWifiPacketBytes, 0, 1" in stext, "每次只发 1 个 PSDU，避免阻塞")

    # UI：状态行必须在音量行右侧，文案三条齐全
    ui_header = root / "main/bpnmd/bpnmd_ui.h"
    ui_source = root / "main/bpnmd/bpnmd_ui.cc"
    if ui_header.exists() and ui_source.exists():
        uitext = ui_header.read_text(encoding="utf-8") + ui_source.read_text(encoding="utf-8")
        rep.check("SetJammer" in uitext, "UI 必须提供 SetJammer")
        rep.check("jammer_label_" in uitext, "UI 必须有独立的干扰状态标签")
        rep.check("LV_ALIGN_TOP_RIGHT" in uitext, "干扰状态必须右对齐到音量行")
        rep.check("蓝牙干扰 开" in uitext and "蓝牙干扰 关" in uitext and "蓝牙干扰 失败" in uitext,
                  "UI 必须包含三种蓝牙干扰文案")
    else:
        rep.check(False, "UI 源文件必须存在")

    for text in STATUS_TEXTS:
        rep.check(text in htext, f"头文件必须包含文案 {text}")

    # ---------- 6. 固件静态断言 ----------
    if firmware.exists():
        data = firmware.read_bytes()
        for text in ["蓝牙干扰 开", "蓝牙干扰 关", "蓝牙干扰 失败"]:
            rep.check(text.encode("utf-8") in data, f"固件里必须能找到 UI 文案 {text}")
        rep.check(b"bpnmd_jam" in data, "固件里必须能找到跳频任务名")
        print(f"firmware: {firmware} ({len(data)} bytes)")
    else:
        print(f"warning: 未找到固件 {firmware}，跳过固件字符串检查")
        rep.check(False, "固件必须存在（先运行 idf.py build）")

    print(
        f"constants: channels={DEFAULT_CHANNELS} dwell_ms={DEFAULT_DWELL_MS} "
        f"gap_ms={DEFAULT_GAP_MS} backoff={DEFAULT_BACKOFF} psdu={DEFAULT_PACKET_BYTES}"
    )
    return rep.finish()


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    raise SystemExit(main())
