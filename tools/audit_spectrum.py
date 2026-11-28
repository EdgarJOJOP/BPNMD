"""审计当前 1-800Hz 带限的实际带宽，并对比正确的 4 阶 Butterworth 设计。

纯离线数值实验，不碰工程文件。
"""
import numpy as np

FS = 4000


def svf_f(fc, fs, q_damp):
    """与 bpnmd_dsp.c 相同的 Chamberlin 调谐 + 稳定钳制。"""
    f = 2.0 * np.sin(np.pi * fc / fs)
    limit = 1.0 / q_damp
    return min(f, limit)


def run_svf(x, f1, q1, f2, q2, f3, q3):
    """三级 SVF：hp(f1,q1) -> lp(f2,q2) -> lp(f2,q3)，与 C 版逐式对应。"""
    st = [0.0] * 6
    out = np.empty(len(x))
    for i, xi in enumerate(x):
        st[0] += f1 * st[1]
        hp = xi - st[0] - q1 * st[1]
        st[1] += f1 * hp

        st[2] += f2 * st[3]
        l1 = hp - st[2] - q2 * st[3]
        st[3] += f2 * l1

        st[4] += f2 * st[5]
        l2 = st[2] - st[4] - q3 * st[5]
        st[5] += f2 * l2
        out[i] = st[4]
    return out


def biquad_lp(fc, fs, q):
    w0 = 2.0 * np.pi * fc / fs
    cw, sw = np.cos(w0), np.sin(w0)
    alpha = sw / (2.0 * q)
    b0 = (1.0 - cw) / 2.0
    b1 = 1.0 - cw
    b2 = b0
    a0 = 1.0 + alpha
    a1 = -2.0 * cw
    a2 = 1.0 - alpha
    return (b0 / a0, b1 / a0, b2 / a0, a1 / a0, a2 / a0)


def run_biquad(x, coef):
    b0, b1, b2, a1, a2 = coef
    z1 = z2 = 0.0
    out = np.empty(len(x))
    for i, xi in enumerate(x):
        y = b0 * xi + z1
        z1 = b1 * xi - a1 * y + z2
        z2 = b2 * xi - a2 * y
        out[i] = y
    return out


def run_hp1(x, fc, fs):
    """1 阶高通（RC 双线性），去掉直流与次声。"""
    a = np.exp(-2.0 * np.pi * fc / fs)
    lp = 0.0
    out = np.empty(len(x))
    for i, xi in enumerate(x):
        lp = a * lp + (1.0 - a) * xi
        out[i] = xi - lp
    return out


def resp_db(fn, n=8192):
    imp = np.zeros(n)
    imp[0] = 1.0
    y = fn(imp)
    sp = np.abs(np.fft.rfft(y))
    f = np.fft.rfftfreq(n, 1.0 / FS)
    db = 20.0 * np.log10(np.maximum(sp, 1e-12))
    return f, db - db.max()


def key_points(f, db, label):
    def at(fc):
        return db[np.argmin(np.abs(f - fc))]

    # -3 dB 上限与下限
    above = f[(db <= -3.0) & (f > 20.0)]
    hi3 = above[0] if len(above) else float('nan')
    below = f[(db <= -3.0) & (f < 20.0)]
    lo3 = below[-1] if len(below) else float('nan')
    print('%-22s  -3dB 上限 %6.0f Hz   -3dB 下限 %5.0f Hz | 100Hz %+6.1f  300Hz %+6.1f  '
          '500Hz %+6.1f  800Hz %+6.1f  1200Hz %+6.1f  1600Hz %+6.1f'
          % (label, hi3, lo3, at(100), at(300), at(500), at(800), at(1200), at(1600)))
    return hi3


def noise_share(fn, n=200000, label=''):
    rng = np.random.default_rng(1234)
    x = rng.standard_normal(n)
    y = fn(x)
    y = y - y.mean()
    w = np.hanning(len(y))
    sp = np.abs(np.fft.rfft(y * w)) ** 2
    f = np.fft.rfftfreq(len(y), 1.0 / FS)
    m = f >= 5.0
    sp, f = sp[m], f[m]
    tot = sp.sum()
    share = lambda lo, hi: float(sp[(f >= lo) & (f < hi)].sum() / tot * 100)
    centroid = float((f * sp).sum() / sp.sum())
    rms = float(np.sqrt(np.mean(y * y)))
    print('%-22s  1-800Hz %5.1f%%  800-2000 %5.1f%%  重心 %5.1f Hz  rms=%.3f (%.1f dBFS)'
          % (label, share(1, 800), share(800, 2000), centroid, rms, 20 * np.log10(max(rms, 1e-9))))
    return rms


def main():
    print('=== 当前实现（Chamberlin SVF + 稳定钳制，fs=4000）===')
    f1 = svf_f(60.0, FS, 0.7)
    f2 = svf_f(800.0, FS, 1.414)
    f3 = svf_f(20.0, FS, 1.43)
    print('钳制后系数: hp f1=%.3f (60Hz 时钳前 %.3f)  lp f2=%.3f (800Hz 时钳前 %.3f)  hp3 f3=%.3f'
          % (f1, 2 * np.sin(np.pi * 60 / FS), f2, 2 * np.sin(np.pi * 800 / FS), f3))

    cur = lambda x: run_svf(x, f1, 1.414, f2, 1.414, f2, 1.414)
    f, db = resp_db(cur)
    key_points(f, db, 'current SVF')

    print('\n=== 对照：4 阶 Butterworth 800Hz（2 级 biquad，Q=0.5412/1.3066）+ 1 阶高通 20Hz ===')
    q1, q2 = 0.54119610, 1.30656296
    c1, c2 = biquad_lp(800.0, FS, q1), biquad_lp(800.0, FS, q2)
    new = lambda x: run_biquad(run_biquad(run_hp1(x, 20.0, FS), c1), c2)
    f2r, db2 = resp_db(new)
    key_points(f2r, db2, 'butterworth x4')

    print('\n=== 对白噪声的能量分布 ===')
    r_cur = noise_share(cur, label='current SVF')
    r_new = noise_share(new, label='butterworth x4')
    print('\n增益平衡：当前 SVF 等效 rms 增益 %.3f，新滤波器 %.3f，makeup 应乘 %.2f 倍（原 4.0 -> %.2f）'
          % (r_cur, r_new, r_cur / r_new, 4.0 * r_cur / r_new))


if __name__ == '__main__':
    main()
