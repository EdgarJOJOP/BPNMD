#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
BPNMD_bata.html NoiseProcessor 的 1:1 Python 参考实现。
用于在 PC 上验证算法可移植性并生成 WAV，作为 ESP32 C 版的对拍基准。
算法逐行对照 page.html 的 AudioWorklet process()（L245-376）。
"""
import math
import struct
import wave
import sys

TAU = 2.0 * math.pi
SR = 48000


def js_mod(a, b):
    """JS 的 % 语义：结果符号与被除数一致。"""
    return a - b * math.trunc(a / b)


class Sfc32:
    """sfc32 PRNG，作为 WebCrypto 的可复现替代（C 版使用同一算法）。"""
    def __init__(self, seed=0x9E3779B9):
        self.a = seed & 0xFFFFFFFF
        self.b = 0x243F6A88
        self.c = 0xB7E15162
        self.d = 0xDEADBEEF
        for _ in range(16):
            self.next_u32()

    def next_u32(self):
        a, b, c, d = self.a, self.b, self.c, self.d
        s = (a + b) & 0xFFFFFFFF
        a = (b ^ (b >> 9)) & 0xFFFFFFFF
        b = (c + (c << 3)) & 0xFFFFFFFF
        c = ((c << 21) | (c >> 11)) & 0xFFFFFFFF
        d = (d + 1) & 0xFFFFFFFF
        s = (s + d) & 0xFFFFFFFF
        c = (c + s) & 0xFFFFFFFF
        self.a, self.b, self.c, self.d = a, b, c, d
        return s

    def rand(self):
        return self.next_u32() / 4294967296.0


class NoiseProcessor:
    def __init__(self, sr=SR):
        self.sr = sr
        self.state = [0.0] * 8
        self.state[4] = 0.5
        self.state[5] = 0.5
        self.state[6] = 0.5
        self.state[7] = 0.5
        self.delayLine = [0.0] * 512
        self.delayIdx = 0
        self.rng = Sfc32()

        self.p = {
            'ch1_type': 2, 'ch1_gain': 0.45, 'ch1_hp': 60.0, 'ch1_q': 0.7,
            'ch2_type': 2, 'ch2_gain': 0.40, 'ch2_sub': 0.25, 'ch2_lpf': 800.0,
            'ch3_type': 2, 'ch3_gain': 0.45, 'ch3_hp': 20.0, 'ch3_phase': 0.0,
            'ch4_type': 2, 'ch4_gain': 0.40, 'ch4_modRate': 0.3,
            'master_gain': 0.70,
            'nonlinear_mix': 0.35, 'intermod': 0.25,
            'chaos_rate': 0.015,
            'crypto_inject': 0.30,
            'crypto_direct': 0.25,
            'spectral_saturate': 0.40,
            'formant_mix': 0.15,
            'subband_depth': 0.20,
            'hos_exponent': 0.10,
            'adversarial': 0.10,
            'fake_heart': 0.01,
        }

        self.sampleCount = 0
        self.cryptoCountdown = 0

        self.flt = [0.0] * 6
        self.f3 = 0.00285
        self.q3 = 1.43
        self.dl3 = [0.0] * 32768
        self.dl3Idx = 0
        self.dly3 = 0

        self.bp = [0.0] * 6
        self.bpF1 = 1.4e-4
        self.bpF2 = 0.114
        self.bpQ1 = 1.414
        self.bpQ2 = 1.414
        self.bpQ3 = 1.414
        self.makeup = 4.0

        self.pinkState = [0.0] * 7
        self.formant = [0.0] * 4
        self.subbandPhase = [0.0] * 8
        self.wPulse = 0
        self.wPulseVal = 0.0

        self.frameGain = 1.0
        self.frameGainCounter = 0

        self.satFcLp = 800.0
        self.satFcHp = 1.0
        self.satRefreshCounter = 0
        self.satLP = [0.0] * 2
        self.satHP = [0.0] * 2
        self.satCoefLp = math.exp(-TAU * 800.0 / sr)
        self.satCoefHp = math.exp(-TAU * 1.0 / sr)

    # ---------- 随机 ----------
    def rand(self):
        return self.rng.rand()

    def randn(self):
        u1 = self.rand()
        u2 = self.rand()
        return math.sqrt(-2.0 * math.log(u1 + 1e-10)) * math.cos(TAU * u2)

    # ---------- 混沌 ----------
    def chaos_step(self):
        s = self.state
        t = self.sampleCount
        cr = self.p['chaos_rate']
        cryptoMod = self.rand() * 0.2
        r0 = 3.6 + 0.4 * (0.5 + 0.5 * math.sin(t * cr * 0.15 + s[3] * 12)) + cryptoMod * self.rand()
        r1 = 3.7 + 0.3 * (0.5 + 0.5 * math.cos(t * cr * 0.11 + s[0] * 18)) + cryptoMod * self.rand()
        r2 = 3.8 + 0.2 * (0.5 + 0.5 * math.sin(t * cr * 0.09 + s[5] * 25)) + cryptoMod * self.rand()
        r3 = 3.9 + 0.1 * (0.5 + 0.5 * math.cos(t * cr * 0.13 + s[1] * 14)) + cryptoMod * self.rand()
        cp = self.p['intermod'] * 0.4
        fb = self.p['nonlinear_mix'] * 0.15
        ci = self.p['crypto_inject']
        dl = self.delayLine
        d0 = dl[(self.delayIdx - 1) & 511]
        d1 = dl[(self.delayIdx - 3) & 511]
        d2 = dl[(self.delayIdx - 7) & 511]
        d3 = dl[(self.delayIdx - 11) & 511]
        c0 = ci * (self.rand() - 0.5) * 3.0
        c1 = ci * (self.rand() - 0.5) * 3.0
        c2 = ci * (self.rand() - 0.5) * 3.0
        c3 = ci * (self.rand() - 0.5) * 3.0
        n0 = r0 * s[0] * (1 - s[0]) + cp * math.sin(s[1] * 20 + s[2] * 15) + fb * d0 + c0
        n1 = r1 * s[1] * (1 - s[1]) + cp * math.cos(s[2] * 25 + s[3] * 10) + fb * d1 + c1
        n2 = r2 * s[2] * (1 - s[2]) + cp * math.sin(s[3] * 18 + s[0] * 22) + fb * d2 + c2
        n3 = r3 * s[3] * (1 - s[3]) + cp * math.cos(s[0] * 28 + s[1] * 12) + fb * d3 + c3
        if self.rand() < 0.05:
            s[0] = self.rand()
            s[1] = self.rand()
            s[2] = self.rand()
            s[3] = self.rand()
            return (self.rand() - 0.5) * 2.0
        n4 = 0.92 * s[4] + 0.08 * math.sin(s[0] * 60 + s[1] * 40)
        n5 = 0.88 * s[5] + 0.12 * math.cos(s[2] * 50 + s[3] * 30)
        n6 = 0.95 * s[6] + 0.05 * (s[0] + s[1] + s[2] + s[3]) * 0.25
        n7 = 0.82 * s[7] + 0.18 * math.sin(t * cr * 0.05 + s[6] * 80)
        s[0] = n0 - math.floor(n0)
        s[1] = n1 - math.floor(n1)
        s[2] = n2 - math.floor(n2)
        s[3] = n3 - math.floor(n3)
        s[4] = max(0.0, min(1.0, n4))
        s[5] = max(0.0, min(1.0, (n5 + 1.0) * 0.5))
        s[6] = max(0.0, min(1.0, n6))
        s[7] = max(0.0, min(1.0, n7))
        for si in range(8):
            if math.isnan(s[si]) or not math.isfinite(s[si]):
                s[si] = self.rand()
        out = ((s[0] - 0.5) * 2 * 0.28 + (s[1] - 0.5) * 2 * 0.24 +
               (s[2] - 0.5) * 2 * 0.20 + (s[3] - 0.5) * 2 * 0.16 +
               math.sin(s[4] * 80) * 0.08 + math.cos(s[5] * 60) * 0.04)
        dl[self.delayIdx & 511] = out * 0.5 + 0.5
        self.delayIdx = (self.delayIdx + 1) & 511
        return max(-1.0, min(1.0, out))

    # ---------- 噪声 ----------
    def pink_noise(self):
        w = self.randn()
        b = self.pinkState
        b[0] = 0.99886 * b[0] + w * 0.0555179
        b[1] = 0.99332 * b[1] + w * 0.0750759
        b[2] = 0.96900 * b[2] + w * 0.1538520
        b[3] = 0.86650 * b[3] + w * 0.3104856
        b[4] = 0.55000 * b[4] + w * 0.5329522
        b[5] = -0.7616 * b[5] - w * 0.0168980
        p = (b[0] + b[1] + b[2] + b[3] + b[4] + b[5] + b[6] + w * 0.5362) * 0.11
        b[6] = w * 0.115926
        return max(-1.0, min(1.0, p))

    def water_noise(self):
        mod = 0.5 + 0.5 * math.sin(self.state[4] * 40 + self.state[5] * 30 +
                                  self.delayLine[(self.delayIdx - 5) & 511] * 10)
        if self.wPulse <= 0:
            if self.rand() < 0.02:
                self.wPulseVal = self.randn() * (0.3 + self.rand() * 0.7)
                self.wPulse = int(30 + self.rand() * 150)
            else:
                self.wPulseVal = 0.0
                self.wPulse = 1 + int(self.rand() * 15)
        self.wPulse -= 1
        base = self.randn()
        return max(-1.0, min(1.0, base * mod * 0.6 + self.wPulseVal * 0.3 + self.randn() * 0.1))

    # ---------- 滤波 ----------
    def saturate(self, signal):
        ss = self.p['spectral_saturate']
        if ss < 0.01:
            return signal
        aLp = self.satCoefLp
        aHp = self.satCoefHp
        sl = self.satLP
        sh = self.satHP
        sl[0] = sl[0] * aLp + signal * (1 - aLp)
        sl[1] = sl[1] * aLp + sl[0] * (1 - aLp)
        lp = sl[1]
        hpSig = signal - lp
        sh[0] = sh[0] * aHp + hpSig * (1 - aHp)
        sh[1] = sh[1] * aHp + sh[0] * (1 - aHp)
        bandpass = hpSig - sh[1]
        return signal * (1 - ss) + bandpass * (1 + ss * 2)

    def band(self, x):
        st = self.bp
        st[0] += self.bpF1 * st[1]
        hp = x - st[0] - self.bpQ1 * st[1]
        st[1] += self.bpF1 * hp
        st[2] += self.bpF2 * st[3]
        l1 = hp - st[2] - self.bpQ2 * st[3]
        st[3] += self.bpF2 * l1
        st[4] += self.bpF2 * st[5]
        l2 = st[2] - st[4] - self.bpQ3 * st[5]
        st[5] += self.bpF2 * l2
        return st[4]

    # ---------- 主循环 ----------
    def process(self, n):
        out = [0.0] * n
        p = self.p
        self.cryptoCountdown -= n
        if self.cryptoCountdown <= 0:
            self.cryptoCountdown = 3000 + int(self.rand() * 10000)
            for i in range(8):
                self.state[i] = js_mod(self.state[i] + self.rand() * 0.15, 1.0)

        for i in range(n):
            self.satRefreshCounter += 1
            if self.satRefreshCounter >= 64:
                self.satRefreshCounter = 0
                sr = self.sr
                self.satFcLp = 400.0 + self.rand() * 1200.0
                self.satFcHp = 1.0 + self.rand() * 79.0
                self.satCoefLp = math.exp(-TAU * self.satFcLp / sr)
                self.satCoefHp = math.exp(-TAU * self.satFcHp / sr)
                hp1f = min(800.0, max(1.0, p['ch1_hp'] or 60.0))
                q1f = min(10.0, max(0.1, p['ch1_q'] or 0.7))
                lp2f = min(800.0, max(20.0, p['ch2_lpf'] or 800.0))
                hp3f = min(800.0, max(1.0, p['ch3_hp'] or 20.0))
                hpEff = min(hp1f, lp2f * 0.9)
                self.bpF1 = 2.0 * math.sin(math.pi * hpEff / sr)
                self.bpQ1 = 1.0 / q1f
                self.bpF2 = 2.0 * math.sin(math.pi * lp2f / sr)
                self.f3 = 2.0 * math.sin(math.pi * hp3f / sr)
                self.dly3 = min(32767, int(round(min(500.0, max(0.0, p['ch3_phase'] or 0.0)) / 1000.0 * sr)))

            # ch1
            t1 = p['ch1_type']
            if t1 == 1:
                ch1 = self.randn() * 0.5 + p['crypto_direct'] * (self.rand() - 0.5)
            elif t1 == 2:
                ch1 = self.chaos_step() * (1 - p['crypto_direct'] * 0.3) + (self.rand() - 0.5) * p['crypto_direct'] * 0.5
            elif t1 == 3:
                ch1 = self.water_noise() * (1 - p['crypto_direct'] * 0.2) + self.randn() * p['crypto_direct'] * 0.3
            else:
                ch1 = self.pink_noise() * (1 - p['crypto_direct'] * 0.2) + self.randn() * p['crypto_direct'] * 0.3

            # ch2
            t2 = p['ch2_type']
            if t2 == 1:
                ch2 = self.water_noise()
            elif t2 == 2:
                ch2 = self.chaos_step() * 0.6 + self.pink_noise() * 0.4
            else:
                ch2 = self.pink_noise()
            ch2 = ch2 * (1 - p['crypto_direct'] * 0.3) + (self.rand() - 0.5) * p['crypto_direct'] * 0.6
            ch2 += math.sin(self.state[6] * 100 + self.state[4] * 50) * p['ch2_sub']

            # ch3
            t3 = p['ch3_type']
            if t3 == 1:
                ch3 = self.randn() * 0.5
            elif t3 == 2:
                ch3 = self.water_noise() * 0.5 + self.chaos_step() * 0.5
            else:
                ch3 = self.chaos_step()
            ch3 = ch3 * (1 - p['crypto_direct'] * 0.25) + (self.rand() - 0.5) * p['crypto_direct'] * 0.5

            thetaEnv = 0.5 + 0.5 * math.sin(self.state[4] * 60 + self.sampleCount * (4.5 + self.state[7] * 2.5) * 0.0001)
            betaEnv = 0.5 + 0.5 * math.cos(self.state[5] * 80 + self.sampleCount * (18.0 + self.state[6]) * 0.0001)

            # ch4
            t4 = p['ch4_type']
            if t4 == 0:
                ch4 = self.chaos_step() * (0.2 + 0.3 * thetaEnv + 0.3 * betaEnv) + self.randn() * 0.15 * p['ch4_modRate'] * (1 + p['crypto_direct'])
            elif t4 == 1:
                ch4 = self.pink_noise() * (0.4 + 0.3 * thetaEnv + 0.3 * betaEnv) + self.randn() * 0.1 * p['ch4_modRate'] * (1 + p['crypto_direct'])
            else:
                ch4 = self.randn() * (0.3 + 0.3 * thetaEnv + 0.3 * betaEnv) + self.randn() * 0.15 * p['ch4_modRate'] * (1 + p['crypto_direct'])

            # ch3 整形
            self.dl3[self.dl3Idx & 32767] = ch3
            _dl3s = self.dl3[(self.dl3Idx - self.dly3) & 32767]
            self.dl3Idx = (self.dl3Idx + 1) & 32767
            ch3 = ch3 * 0.5 + _dl3s * 0.5

            self.flt[4] += self.f3 * self.flt[5]
            _hp3s = ch3 - self.flt[4] - self.q3 * self.flt[5]
            self.flt[5] += self.f3 * _hp3s
            ch3 = _hp3s

            nl = p['nonlinear_mix']
            im = p['intermod']
            m1 = (1 - nl) * ch1 + nl * math.tanh(ch2 * ch3 * 2)
            m2 = (1 - nl) * ch2 + nl * math.tanh(ch3 * ch4 * 1.8)
            m3 = (1 - nl) * ch3 + nl * math.sin(ch1 * ch4 * 2.5 + ch2 * 1.2)
            m4 = (1 - nl) * ch4 + nl * math.tanh((ch1 + ch2) * ch3 * 1.5)
            fm1 = m1 + im * math.sin(m2 * 10) * 0.3
            fm2 = m2 + im * math.cos(m3 * 12) * 0.3
            fm3 = m3 + im * math.sin((m1 + m4) * 8) * 0.3
            fm4 = m4 + im * math.tanh(m1 * m3 * 1.5) * 0.3
            sample = (fm1 * p['ch1_gain'] + fm2 * p['ch2_gain'] +
                      fm3 * p['ch3_gain'] + fm4 * p['ch4_gain']) * p['master_gain'] * 0.7
            sample = self.saturate(sample)

            sp = self.sampleCount
            st = self.state
            fm = p['formant_mix']
            sb = p['subband_depth']
            he = p['hos_exponent']
            adv = p['adversarial']
            fh = p['fake_heart']
            ff = self.formant
            ff0 = 0.97 + st[0] * 0.025
            ff1 = 0.98 + st[1] * 0.015
            ff2 = 0.985 + st[2] * 0.01
            ff3 = 0.99 + st[3] * 0.008
            ff[0] = ff[0] * ff0 + sample * (1 - ff0)
            ff[1] = ff[1] * ff1 + ff[0] * (1 - ff1)
            ff[2] = ff[2] * ff2 + ff[1] * (1 - ff2)
            ff[3] = ff[3] * ff3 + ff[2] * (1 - ff3)
            formantOut = (ff[0] * 0.7 + ff[1] * 0.5 + ff[2] * 0.25 + ff[3] * 0.15) * 0.5
            sample = (1 - fm) * sample + fm * formantOut

            sbPhase = self.subbandPhase
            for b in range(8):
                sbPhase[b] = js_mod(sbPhase[b] + st[b % 4] * 0.5 + st[(b + 1) % 4] * 0.3 + st[(b + 2) % 4] * 0.2, TAU)
            interleave = (math.sin(sbPhase[0]) * 0.02 + math.sin(sbPhase[3]) * 0.015 +
                          math.sin(sbPhase[5]) * 0.01)
            sample += interleave * sb

            alpha = 0.7 + he * (abs(st[4]) * 0.8)
            sample = math.copysign(abs(sample) ** alpha, sample)
            sample += adv * math.sin(st[0] * 400 + st[1] * 200) * 0.003
            sample += self.randn() * adv * 0.015
            heartPhase = st[3] * 1000 + sp * (1.2 + st[4] * 0.3) * 0.0001
            sample += math.sin(heartPhase) * fh * 0.035

            self.frameGainCounter += 1
            if self.frameGainCounter >= 64:
                self.frameGainCounter = 0
                self.frameGain = self.frameGain * 0.5 + 0.5 * (0.78 + self.rand() * 0.44)

            # float32 最低位翻转（对应 TypedArray 别名技巧）
            b32 = struct.unpack('<I', struct.pack('<f', sample))[0]
            if self.rand() < 0.008:
                b32 ^= 1
            sample = struct.unpack('<f', struct.pack('<I', b32))[0]

            sample *= self.frameGain
            sample = math.tanh(sample * 1.8) * 0.85
            sample = max(-0.95, min(0.95, self.band(sample) * self.makeup))

            if self.sampleCount % 1000 < 5:
                sample += 0.00012 * math.sin(self.sampleCount * 0.0005)

            out[i] = sample
            self.sampleCount += 1

        return out


def write_wav(path, samples, sr=SR):
    with wave.open(path, 'wb') as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(sr)
        frames = bytearray()
        for s in samples:
            v = int(max(-1.0, min(1.0, s)) * 32767)
            frames += struct.pack('<h', v)
        w.writeframes(bytes(frames))


def main():
    seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 5.0
    out_path = sys.argv[2] if len(sys.argv) > 2 else 'bpnmd_ref.wav'
    n = int(SR * seconds)
    proc = NoiseProcessor(SR)
    print(f'rendering {seconds}s @ {SR}Hz ...', flush=True)
    samples = []
    block = 512
    for _ in range(0, n, block):
        samples.extend(proc.process(block))
    samples = samples[:n]
    write_wav(out_path, samples, SR)
    peak = max(abs(x) for x in samples)
    rms = math.sqrt(sum(x * x for x in samples) / len(samples))
    print(f'wrote {out_path}')
    print(f'samples={n} peak={peak:.4f} rms={rms:.4f} ({20*math.log10(max(rms,1e-12)):.1f} dBFS)')


if __name__ == '__main__':
    main()
