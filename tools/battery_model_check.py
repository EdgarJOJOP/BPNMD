"""逐分支穷举验证 BpnmdBatteryModel 的算法（与 bpnmd_battery.cc 逐行对应）。

覆盖：
  A. 曲线单调性与边界
  B. 满充端点学习（30 次样本触发）
  C. 放空端点学习（需静置 >= 60 s）
  D. 满充锁 / 解锁（补电不掉格）
  E. 迟滞（小幅抖动不改显示）
"""
import sys

KX = [0.000, 0.111, 0.222, 0.333, 0.389, 0.444, 0.500, 0.556,
      0.667, 0.722, 0.778, 0.833, 0.889, 0.944, 1.000]
KS = [0.0, 1.0, 3.0, 8.0, 15.0, 25.0, 35.0, 50.0,
      65.0, 72.0, 80.0, 85.0, 90.0, 95.0, 100.0]

fails = []
checks = 0


def check(name, ok, detail=""):
    global checks
    checks += 1
    if not ok:
        fails.append("%s  %s" % (name, detail))
    print("%-38s %s  %s" % (name, "PASS" if ok else "FAIL", detail))


class Model:
    def __init__(self, full=4200, empty=3300):
        self.full = full
        self.empty = empty
        self.pct = -1
        self.samples = 0
        self.learned_full = False
        self.learned_empty = False
        self.full_lock = False
        self.last_mv = 0
        self.stable_ms = 0
        self.full_cand = 0

    def curve(self, mv):
        if mv <= self.empty:
            return 0
        if mv >= self.full:
            return 100
        span = self.full - self.empty
        if span <= 0:
            return 0
        x = (mv - self.empty) / span
        for i in range(1, len(KX)):
            if x <= KX[i]:
                dx = KX[i] - KX[i - 1]
                t = (x - KX[i - 1]) / dx if dx > 1e-6 else 0.0
                return int(KS[i - 1] + (KS[i] - KS[i - 1]) * t + 0.5)
        return 100

    def update(self, mv, charging, dt_ms=10000):
        if mv <= 0:
            return self.pct if self.pct >= 0 else 0
        if self.last_mv > 0:
            if abs(mv - self.last_mv) <= 4:
                if 0 < dt_ms < 120000:
                    self.stable_ms += dt_ms
            else:
                self.stable_ms = 0
        self.last_mv = mv

        span = self.full - self.empty
        near_full = charging and span > 0 and mv >= self.empty + span * 85 // 100
        if near_full:
            self.full_cand += 1
            if self.full_cand >= 30:
                self.full_cand = 0
                target = (self.full * 4 + mv) // 5
                target = max(4050, min(4250, target))
                if not self.learned_full or abs(target - self.full) >= 5:
                    self.full = target
                    self.learned_full = True
        else:
            self.full_cand = 0

        near_empty = (not charging) and span > 0 and \
            mv <= self.empty + span * 8 // 100 and self.stable_ms >= 60000
        if near_empty:
            target = (self.empty * 4 + mv) // 5
            target = max(3000, min(3450, target))
            if not self.learned_empty or abs(target - self.empty) >= 5:
                self.empty = target
                self.learned_empty = True

        pct = self.curve(mv)
        if (not charging) and self.stable_ms >= 120000 and self.pct >= 0:
            pct = (pct * 9 + self.pct) // 10

        if charging and mv >= self.full - 20:
            self.full_lock = True
        elif self.full_lock and mv < self.full - 60:
            self.full_lock = False
        if self.full_lock:
            pct = 100

        if self.pct >= 0 and abs(pct - self.pct) <= 2 and self.stable_ms < 120000:
            pct = self.pct
        pct = max(0, min(100, pct))
        self.pct = pct
        self.samples += 1
        return pct


print("=== A. 曲线单调性与边界 ===")
m = Model()
prev = -1
mono = True
for mv in range(3000, 4300, 1):
    p = m.curve(mv)
    if p < prev:
        mono = False
        print("  非单调 at", mv, p, prev)
        break
    prev = p
check("A1 monotonic 3000..4300", mono)
check("A2 empty clamp", m.curve(3300) == 0 and m.curve(3299) == 0, "%d" % m.curve(3300))
check("A3 full clamp", m.curve(4200) == 100 and m.curve(4300) == 100, "%d" % m.curve(4200))
check("A4 range 0..100", all(0 <= m.curve(v) <= 100 for v in range(3200, 4300)))
for v, expect in ((3700, 25), (3900, 65), (4000, 80), (4100, 90)):
    got = m.curve(v)
    check("A5 curve %dmV" % v, abs(got - expect) <= 2, "got=%d expect~%d" % (got, expect))

print("\n=== B. 满充端点学习 ===")
m = Model()
p0 = m.full
for i in range(29):
    m.update(4172, True)
mid = m.full
m.update(4172, True)          # 第 30 次触发
check("B1 no learn before 30", mid == p0, "full=%d" % mid)
check("B2 learn after 30", m.full != p0 and m.learned_full, "full=%d" % m.full)
check("B3 clamp 4050..4250", 4050 <= m.full <= 4250, "full=%d" % m.full)
m2 = Model()
for i in range(30):
    m2.update(4090, True)     # 刚过 85% 门限
check("B4 learn near threshold", m2.full <= 4200, "full=%d" % m2.full)

print("\n=== C. 放空端点学习（需静置）===")
m = Model()
for i in range(10):
    m.update(3350, False, 10000)   # 累计 stable 100 s
check("C1 stable accumulated", m.stable_ms >= 60000, "stable=%d" % m.stable_ms)
check("C2 empty learned toward observed", m.learned_empty and m.empty >= 3300, "empty=%d" % m.empty)
m3 = Model()
for i in range(5):
    m3.update(3350, False, 10000)  # 只有 50 s
check("C3 not learned before 60s", not m3.learned_empty, "stable=%d" % m3.stable_ms)

print("\n=== D. 满充锁 ===")
m = Model()
m.update(4200, True)               # 触发锁
check("D1 lock on full", m.full_lock and m.pct == 100, "pct=%d" % m.pct)
for mv in (4190, 4185, 4150, 4145):
    m.update(mv, True)
check("D2 stay 100 while charging dip", m.pct == 100, "pct=%d" % m.pct)
m.update(4130, True)               # full-70 < full-60，解锁
check("D3 unlock below full-60", not m.full_lock, "lock=%d" % m.full_lock)

print("\n=== E. 迟滞 ===")
m = Model()
m.update(4000, False, 10000)
base = m.pct
m.update(4005, False, 10000)       # 曲线变化 <=2 且未静置
check("E1 hold on small drift", m.pct == base, "%d -> %d" % (base, m.pct))

print("\n=== 汇总 ===")
print("checks=%d failed=%d" % (checks, len(fails)))
for f in fails:
    print("  FAIL:", f)
sys.exit(1 if fails else 0)
