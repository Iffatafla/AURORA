#!/usr/bin/env python3
"""
AURORA - identifikasi filter Kalman skalar untuk SATU subsistem dari log CSV.
Menggantikan lamp_kf_identify.py (yang hanya untuk daya lampu).

Model (state skalar, N input):
    x_k = A*x_{k-1} + sum_j B_j*u_{j,k} + c + w_k      w ~ N(0, Q)
    z_k = x_k + v_k                                      v ~ N(0, R)
z = pengukuran subsistem, u = input model; keduanya dipilih dari kolom CSV logger.

Contoh (nama kolom = header CSV logger):
  daya lampu : --name lamp_power   --z V_main,I_main --u duty
  suhu lampu : --name lamp_thermal --z NTC4 --u duty,T_LM75 --decimate 10
  baterai    : --name battery      --z V_bat --u I_bat
  PV         : --name pv           --z V_pv,I_pv --u lux
  (koma atau * di --z berarti dikalikan, mis. V*I = daya)

  python kf_identify.py --name lamp_power --z V_main,I_main --u duty \
         --train lamp_train.csv --val lamp_val.csv [--fault lamp_fault.csv]
  python kf_identify.py --demo

Hasil: params_<name>.h (dipakai aurora_main.ino bersama kf_core.h).
"""
import argparse
import math
import re
import numpy as np

CHI2_1DOF = {0.95: 3.841, 0.99: 6.635, 0.999: 10.828}
NIS_CLIP = 10.828   # tiap NIS dipotong di sini sebelum dirata-rata, agar satu spike tidak memicu jendela (= kf_core.h)


# ------------------------------------------------------------------ data
def load_table(path):
    """Baca CSV logger. Tahan sampah boot ESP32, baris '#', baris terpotong, NaN."""
    with open(path, errors="ignore") as f:
        lines = [ln.strip() for ln in f]
    h = next((k for k, ln in enumerate(lines) if ln.startswith("t,")), None)
    if h is None:
        raise SystemExit(f"{path}: baris header yang diawali 't,' tidak ditemukan")
    header = [c.strip() for c in lines[h].split(",")]
    rows = []
    for ln in lines[h + 1:]:
        parts = ln.split(",")
        if len(parts) != len(header):
            continue
        try:
            rows.append([float(x) for x in parts])
        except ValueError:
            continue
    if not rows:
        raise SystemExit(f"{path}: tidak ada baris data yang valid")
    arr = np.array(rows)
    return {c: arr[:, k] for k, c in enumerate(header)}


def parse_files(spec):
    return [f.strip() for f in spec.split(",") if f.strip()]


def parse_cols(spec):
    return [c.strip() for c in re.split(r"[*,]", spec) if c.strip()]


def block_mean(a, n):
    m = (len(a) // n) * n
    a = a[:m]
    return a.reshape((m // n, n) + a.shape[1:]).mean(axis=1)


def get_raw(path, zspec, uspec, cols):
    """Kolom mentah (untuk cek sensor beku), baris yang sama dengan get_series tanpa decimation."""
    d = load_table(path)
    zc, uc = parse_cols(zspec), parse_cols(uspec)
    for c in cols:
        if c not in d:
            raise SystemExit(f"{path}: kolom '{c}' tidak ada. Tersedia: {list(d)}")
    ok = np.ones(len(d["t"]), dtype=bool)
    for c in zc + uc:
        ok &= ~np.isnan(d[c])
    return np.column_stack([d[c][ok] for c in cols])


def detect_flat(raw, n_same):
    """Sensor beku: nilai mentah PERSIS sama selama n_same baris berturut-turut (kolom mana pun).
    Hasil diselaraskan dengan nis (tanpa baris pertama). Sama dengan FlatlineDetector di kf_core.h."""
    flag = np.zeros(len(raw), dtype=bool)
    for j in range(raw.shape[1]):
        run = 0
        for k in range(1, len(raw)):
            run = run + 1 if raw[k, j] == raw[k - 1, j] else 0
            flag[k] |= run >= n_same - 1
    return flag[1:]


def get_series(path, zspec, uspec, zscale=1.0, decim=1):
    """Kembalikan t, z, U (n x nu), label, dt_efektif [s]."""
    d = load_table(path)
    zc, uc = parse_cols(zspec), parse_cols(uspec)
    for c in zc + uc:
        if c not in d:
            raise SystemExit(f"{path}: kolom '{c}' tidak ada. Tersedia: {list(d)}")
    z = np.prod([d[c] for c in zc], axis=0) * zscale
    U = np.column_stack([d[c] for c in uc])
    label = d["label"] if "label" in d else np.zeros_like(z)
    ok = ~(np.isnan(z) | np.isnan(U).any(axis=1))
    t, z, U, label = d["t"][ok], z[ok], U[ok], label[ok]
    dt = float(np.median(np.diff(t))) if len(t) > 1 else 1.0
    if decim > 1:
        z, U = block_mean(z, decim), block_mean(U, decim)
        label = block_mean(label, decim) > 0
        label = label.astype(float)
        t = t[::decim][:len(z)]
    return t, z, U, label, dt * decim


def make_demo(n=1800, seed=0, fault_at=None):
    """Lampu sintetis: daya vs duty dengan sedikit lag + noise sensor."""
    rng = np.random.default_rng(seed)
    duty = np.zeros(n)
    level = 1.0
    for k in range(n):
        if k % 120 == 0:
            level = rng.choice([0.2, 0.4, 0.6, 0.8, 1.0])
        duty[k] = level
    x = np.zeros(n)
    x[0] = 30 * duty[0]
    for k in range(1, n):
        x[k] = 0.5 * x[k - 1] + 0.5 * (29.0 * duty[k] + 0.3) + rng.normal(0, 0.05)
    z = x + rng.normal(0, 0.15, n)
    label = np.zeros(n)
    if fault_at is not None:
        z[fault_at:] *= 1.10
        label[fault_at:] = 1
    return np.arange(n, dtype=float), z, duty.reshape(-1, 1), label, 1.0


# --------------------------------------------------------- identifikasi
def identify(segs):
    """Kuadrat terkecil: z_k = A*z_{k-1} + B.u_k + c  (beberapa file -> baris regresi ditumpuk,
    tanpa menyambung akhir file satu dengan awal file berikutnya)"""
    y = np.concatenate([z[1:] for z, U in segs])
    Phi = np.vstack([np.column_stack([z[:-1], U[1:], np.ones(len(z) - 1)]) for z, U in segs])
    theta, *_ = np.linalg.lstsq(Phi, y, rcond=None)
    res = y - Phi @ theta
    dof = max(len(y) - Phi.shape[1], 1)
    cond = np.linalg.cond(Phi)
    return float(theta[0]), theta[1:-1].astype(float), float(theta[-1]), float(res @ res / dof), cond


def estimate_R_diff(z):
    """R dari turunan kedua: untuk sinyal halus + noise putih, var(d2) = 6 sigma^2 (estimator robust MAD)."""
    d2 = z[2:] - 2 * z[1:-1] + z[:-2]
    mad = np.median(np.abs(d2 - np.median(d2)))
    return float((1.4826 * mad) ** 2 / 6.0)


def estimate_R_steady(z, u0, win=30, settle=10):
    """R dari jendela saat input pertama konstan (hanya cocok bila sistem cepat mencapai tunak)."""
    vars_ = []
    start = 0
    for k in range(1, len(u0) + 1):
        if k == len(u0) or abs(u0[k] - u0[start]) > 1e-9:
            seg = z[start + settle:k]
            if len(seg) >= win // 2:
                idx = np.arange(len(seg))
                res = seg - np.polyval(np.polyfit(idx, seg, 1), idx)
                vars_.append(res.var(ddof=2))
            start = k
    return float(np.median(vars_)) if vars_ else None


# ------------------------------------------------------------- filter
def run_kf(z, U, A, B, c, Q, R):
    n = len(z)
    xh, P = z[0], R
    nu = np.zeros(n)
    S = np.zeros(n)
    nis = np.zeros(n)
    for k in range(1, n):
        xp = A * xh + float(U[k] @ B) + c
        Pp = A * P * A + Q
        nu[k] = z[k] - xp
        S[k] = Pp + R
        nis[k] = nu[k] ** 2 / S[k]
        K = Pp / S[k]
        xh = xp + K * nu[k]
        P = (1 - K) * Pp
    return nu[1:], S[1:], nis[1:]


def run_kf_segs(segs, A, B, c, Q, R):
    """run_kf per file (filter mulai ulang di tiap file), hasil disambung."""
    outs = [run_kf(z, U, A, B, c, Q, R) for z, U in segs]
    return tuple(np.concatenate([o[i] for o in outs]) for i in range(3)), [o[2] for o in outs]


def tune_Q(segs, A, B, c, R, Q0):
    """Naikkan Q sampai rata-rata NIS pada data training ~ 1 (filter konsisten). Tidak pernah menurunkan Q."""
    mean_nis = lambda Q: run_kf_segs(segs, A, B, c, Q, R)[0][2].mean()
    if mean_nis(Q0) <= 1.0:
        return Q0, False
    lo = hi = Q0
    while mean_nis(hi) > 1.0 and hi < Q0 * 1e7:
        hi *= 4.0
    for _ in range(40):
        mid = math.sqrt(lo * hi)
        if mean_nis(mid) > 1.0:
            lo = mid
        else:
            hi = mid
    return math.sqrt(lo * hi), True


def fit_QR_ml(segs, A, B, c, scale):
    """Q dan R bersama-sama dengan maximum likelihood inovasi: minimalkan sum(log S + nu^2/S).
    Grid kasar 15x15 (skala log) lalu dua kali penghalusan 11x11 di sekitar titik terbaik."""
    def nll(lq, lr):
        (nu, S, _), _ = run_kf_segs(segs, A, B, c, math.exp(lq), math.exp(lr))
        return float(np.sum(np.log(S) + nu * nu / S))
    lo, hi = math.log(scale * 1e-5), math.log(scale * 10.0)
    gq = gr = np.linspace(lo, hi, 15)
    best = min(((nll(q, r), q, r) for q in gq for r in gr))
    step = gq[1] - gq[0]
    for _ in range(2):
        gq = np.linspace(best[1] - step, best[1] + step, 11)
        gr = np.linspace(best[2] - step, best[2] + step, 11)
        best = min([best] + [(nll(q, r), q, r) for q in gq for r in gr])
        step = gq[1] - gq[0]
    q, r = math.exp(best[1]), math.exp(best[2])
    edge = (abs(best[1] - lo) < 1e-9) or (abs(best[2] - lo) < 1e-9)
    return q, r, edge


def whiteness_lag1(nu):
    nu = nu - nu.mean()
    return float(np.sum(nu[1:] * nu[:-1]) / np.sum(nu * nu))


def detect(nis, thr, n_consec):
    flag = np.zeros(len(nis), dtype=bool)
    run = 0
    for k, v in enumerate(nis):
        run = run + 1 if v > thr else 0
        flag[k] = run >= n_consec
    return flag


def chi2_quantile(p, k):
    """Kuantil chi-square (aproksimasi Wilson-Hilferty, galat < 1% untuk k >= 5)."""
    zt = {0.001: -3.0902, 0.01: -2.3263, 0.99: 2.3263, 0.999: 3.0902}[p]
    h = 2.0 / (9.0 * k)
    return k * max(1.0 - h + zt * math.sqrt(h), 0.0) ** 3


def window_mean(nis, W):
    """Rata-rata NIS (dipotong di NIS_CLIP) W sampel terakhir; NaN sebelum jendela penuh (sama dengan kf_core.h)."""
    m = np.full(len(nis), np.nan)
    c = np.cumsum(np.insert(np.minimum(nis, NIS_CLIP), 0, 0.0))
    m[W - 1:] = (c[W:] - c[:-W]) / W
    return m


def detect_window(nis, W, hi, lo):
    """Flag bila rata-rata NIS jendela > hi (bias/noise) atau < lo (sensor stuck/beku)."""
    m = window_mean(nis, W)
    ok = ~np.isnan(m)
    return ok & ((m > hi) | (m < lo))


def detect_all(nis, thr, n_consec, W, hi, lo):
    return detect(nis, thr, n_consec) | detect_window(nis, W, hi, lo)


def per_seg(fn, nis_list, *args):
    """Terapkan detektor per file lalu sambung (jendela/hitungan tidak melintasi batas file)."""
    return np.concatenate([fn(n, *args) for n in nis_list])


# ----------------------------------------------------------------- ekspor
def fl(x):
    if not math.isfinite(x):
        raise SystemExit(f"nilai tidak valid saat menulis header: {x}")
    s = f"{x:.8g}"
    if not any(ch in s for ch in ".eEn"):
        s += ".0"
    return s + "f"


def write_header(path, name, zspec, uspec, files, A, B, c, Q, R, thr, consec, decim, dt, tau, W, whi, wlo):
    P = re.sub(r"\W", "_", name).upper()
    nu = len(B)
    with open(path, "w") as f:
        f.write("// Dibuat oleh kf_identify.py - jangan diedit manual\n")
        f.write(f"// subsistem : {name}\n")
        f.write(f"// z = {zspec} ; u = [{uspec}] ; dt = {dt:.3f} s ; decimate = {decim}\n")
        f.write(f"// data      : {files}\n")
        f.write("#pragma once\n#include <stdint.h>\n#include \"kf_core.h\"\n\n")
        f.write(f"constexpr int {P}_NU = {nu};\n")
        f.write(f"constexpr KFParams<{nu}> {P} = {{\n")
        f.write(f"  {fl(A)},  // A\n")
        f.write("  { " + ", ".join(fl(b) for b in B) + " },  // B (satu per input)\n")
        f.write(f"  {fl(c)},  // C\n  {fl(Q)},  // Q\n  {fl(R)},  // R\n")
        f.write(f"  {fl(thr)},  // ambang NIS\n  {consec},  // sampel berturut-turut\n")
        f.write(f"  {decim},  // decimation (tick dasar per langkah filter)\n")
        f.write(f"  {int(round(dt * 1000))},  // dt [ms]\n")
        f.write(f"  {W},  // panjang jendela rata-rata NIS\n")
        f.write(f"  {fl(whi)},  // ambang atas rata-rata NIS (bias / noise)\n")
        f.write(f"  {fl(wlo)}  // ambang bawah rata-rata NIS (sensor beku)\n}};\n")
        if tau is not None:
            f.write(f"constexpr float {P}_TAU_S = {fl(tau)};\n")


# ------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--name", default="lamp_power", help="nama subsistem (menentukan nama file dan konstanta)")
    ap.add_argument("--z", help="kolom pengukuran; 'A,B' atau 'A*B' = perkalian")
    ap.add_argument("--u", help="kolom input, pisahkan dengan koma")
    ap.add_argument("--train")
    ap.add_argument("--val")
    ap.add_argument("--fault")
    ap.add_argument("--zscale", type=float, default=1.0, help="pengali pengukuran (mis. -1 bila tanda arus terbalik)")
    ap.add_argument("--decimate", type=int, default=1, help="rata-rata blok N baris (untuk dinamika lambat, mis. suhu)")
    ap.add_argument("--dt", type=float, default=None, help="paksa periode tick dasar [s] (default: dari kolom t); dt filter = dt x decimate")
    ap.add_argument("--r-method", choices=["ml", "diff", "steady"], default="ml",
                    help="ml = Q dan R bersama dengan maximum likelihood (default); diff/steady = cara lama")
    ap.add_argument("--thr", type=float, default=None, help="paksa ambang NIS titik")
    ap.add_argument("--consec", type=int, default=5, help="sampel berturut-turut NIS>ambang untuk flag")
    ap.add_argument("--win", type=int, default=10, help="panjang jendela rata-rata NIS (2..32)")
    ap.add_argument("--whi", type=float, default=None, help="paksa ambang atas rata-rata NIS jendela")
    ap.add_argument("--wlo", type=float, default=None, help="paksa ambang bawah rata-rata NIS jendela")
    ap.add_argument("--flat", default=None, help="kolom mentah yang dicek beku, mis. I_main,V_main")
    ap.add_argument("--flat-n", type=int, default=10, help="jumlah sampel identik berturut-turut = beku")
    ap.add_argument("--no-tune", action="store_true", help="matikan penyesuaian Q ke rata-rata NIS = 1")
    ap.add_argument("--out", default=None, help="default: params_<name>.h")
    ap.add_argument("--demo", action="store_true")
    a = ap.parse_args()
    out = a.out or f"params_{a.name}.h"

    if a.demo:
        zspec, uspec = "demo_power", "duty"
        trs, vas, ft = [make_demo(seed=1)], [make_demo(seed=2)], make_demo(seed=3, fault_at=900)
        tr_files = va_files = []
        files = "sintetis"
    else:
        for need in ("z", "u", "train", "val"):
            if getattr(a, need) is None:
                ap.error(f"--{need} wajib (atau pakai --demo)")
        zspec, uspec = a.z, a.u
        tr_files, va_files = parse_files(a.train), parse_files(a.val)
        trs = [get_series(f, zspec, uspec, a.zscale, a.decimate) for f in tr_files]
        vas = [get_series(f, zspec, uspec, a.zscale, a.decimate) for f in va_files]
        ft = get_series(a.fault, zspec, uspec, a.zscale, a.decimate) if a.fault else None
        files = f"{a.train}, {a.val}" + (f", {a.fault}" if a.fault else "")

    dt = trs[0][4]
    if a.dt:
        dt = a.dt * a.decimate     # --dt = periode tick dasar; dt efektif = dt * decimate
    for f, s_ in zip(tr_files + va_files, trs + vas):
        if abs(s_[4] - dt) > 1e-6 and not a.dt:
            raise SystemExit(f"{f}: periode sampling {s_[4]:g} s berbeda dengan file training pertama ({dt:g} s)")
    seg_tr = [(s_[1], s_[2]) for s_ in trs]
    seg_va = [(s_[1], s_[2]) for s_ in vas]
    z_tr = np.concatenate([z for z, U in seg_tr])
    U_tr = np.vstack([U for z, U in seg_tr])
    print(f"[{a.name}] z={zspec}  u=[{uspec}]  dt={dt:g} s  sampel training={len(z_tr)}"
          + (f" ({len(seg_tr)} file)" if len(seg_tr) > 1 else ""))

    # 1) identifikasi
    A, B, c, var_res, cond = identify(seg_tr)
    if cond > 1e6:
        print("PERINGATAN: matriks regresi hampir singular - input hampir konstan atau saling berkorelasi. "
              "Variasikan input lebih banyak pada data training.")
    R = None
    if a.r_method == "ml":
        Q, R, edge = fit_QR_ml(seg_tr, A, B, c, max(var_res, 1e-12))
        tuned = False
        if edge:
            print("CATATAN: Q atau R mentok di batas bawah grid - noise pengukuran (atau proses) praktis nol")
    elif a.r_method == "steady":
        R = estimate_R_steady(z_tr, U_tr[:, 0])
        if R is None:
            print("PERINGATAN: tidak ada segmen konstan yang cukup panjang, R dihitung dengan metode diff")
    if a.r_method != "ml":
        if R is None:
            R = estimate_R_diff(z_tr)
        Q0 = max(var_res - R * (1 + A * A), 1e-3 * R)
        if a.no_tune:
            Q, tuned = Q0, False
        else:
            Q, tuned = tune_Q(seg_tr, A, B, c, R, Q0)
    print(f"[{a.r_method}] A={A:.5f}  B={np.array2string(B, precision=5)}  c={c:.5f}  R={R:.6g}  Q={Q:.6g}"
          + ("  (Q disesuaikan agar rata-rata NIS ~ 1)" if tuned else ""))
    if not (-0.05 <= A < 1.0):
        print("PERINGATAN: A di luar [0,1) - cek data, periode sampling, dan input")

    # gain tunak dan konstanta waktu
    tau = None
    if 0.0 < A < 1.0:
        g = B / (1 - A)
        print(f"Gain tunak per input = {np.array2string(g, precision=4)} ; offset tunak = {c / (1 - A):.4g}")
        tau = -dt / math.log(A) if A > 0 else None
        if tau and tau > 5 * dt:
            print(f"Konstanta waktu tau = {tau:.1f} s ({tau / 60:.1f} menit). "
                  f"Tahan tiap level uji >= {3 * tau / 60:.0f} menit (3 tau).")
        elif tau:
            print(f"tau = {tau:.2f} s (cepat dibanding dt; sistem praktis mengikuti input seketika)")

    # 2) cek pada data training
    (nu, S, nis), nis_tr_l = run_kf_segs(seg_tr, A, B, c, Q, R)
    print(f"[train] rata-rata NIS={nis.mean():.2f} (target ~1)  rata-rata inovasi={nu.mean():+.4g}  "
          f"autokorelasi lag-1={whiteness_lag1(nu):+.2f} (target ~0)")
    if abs(whiteness_lag1(nu)) > 0.3:
        print("  CATATAN: inovasi tidak putih - model terlalu sederhana atau ada input penting yang belum dimasukkan")

    # 3) validasi -> ambang
    (nu_v, S_v, nis_v), nis_va_l = run_kf_segs(seg_va, A, B, c, Q, R)
    emp = float(np.percentile(nis_v, 99.9))
    print(f"[val]   rata-rata NIS={nis_v.mean():.2f}  lag-1={whiteness_lag1(nu_v):+.2f}  persentil 99.9={emp:.2f}")
    for conf, val in CHI2_1DOF.items():
        fa = per_seg(detect, nis_va_l, val, a.consec).mean() * 100
        print(f"        chi2 {conf * 100:.1f}% ambang={val:.3f}: {fa:.2f}% sampel normal terflag (N={a.consec} berturut-turut)")
    thr = a.thr if a.thr is not None else max(emp, CHI2_1DOF[0.99])
    print(f"-> ambang NIS terpilih = {thr:.3f} (titik awal; tinjau ulang dengan data fault)")

    # detektor jendela: rata-rata W NIS ~ chi2_W / W
    W = a.win
    if not 2 <= W <= 32:
        raise SystemExit("--win harus 2..32 (batas buffer di kf_core.h)")
    # semua data normal (training + validasi) dipakai untuk rentang rata-rata jendela
    mv = per_seg(window_mean, nis_tr_l + nis_va_l, W)
    mv = mv[~np.isnan(mv)]
    # titik awal chi2 99.9% / 0.1%, lalu dilebarkan bila perlu agar SEMUA data normal lolos (margin 20%)
    whi = a.whi if a.whi is not None else max(chi2_quantile(0.999, W) / W, 1.2 * mv.max())
    wlo = a.wlo if a.wlo is not None else min(chi2_quantile(0.001, W) / W, 0.8 * mv.min())
    print(f"[jendela W={W}] train+val: min rata-rata={mv.min():.3f}  maks={mv.max():.3f}  "
          f"persentil 0.1={np.percentile(mv, 0.1):.3f}  99.9={np.percentile(mv, 99.9):.3f}")
    all_l = nis_tr_l + nis_va_l
    fa_w = per_seg(detect_window, all_l, W, whi, wlo).mean() * 100
    fa_all = per_seg(detect_all, all_l, thr, a.consec, W, whi, wlo).mean() * 100
    print(f"-> ambang jendela: atas={whi:.3f} bawah={wlo:.3f} ; sampel normal terflag: "
          f"jendela {fa_w:.2f}%  gabungan {fa_all:.2f}% (train+val)")
    flat_cols = parse_cols(a.flat) if (a.flat and not a.demo) else []
    if flat_cols:
        if a.decimate != 1:
            raise SystemExit("--flat hanya untuk --decimate 1 (cek beku dilakukan per tick mentah)")
        fa_f = np.concatenate([detect_flat(get_raw(f, zspec, uspec, flat_cols), a.flat_n)
                               for f in tr_files + va_files]).mean() * 100
        print(f"-> cek beku {flat_cols} (>= {a.flat_n} sampel identik): sampel normal terflag {fa_f:.2f}% (train+val)")
    if fa_all > 0.5:
        print("  PERINGATAN: alarm palsu > 0.5% pada data normal - naikkan --whi / turunkan --wlo")

    # 4) data fault (opsional)
    if ft is not None:
        _, z_f, U_f, lab_f, _ = ft
        _, _, nis_f = run_kf(z_f, U_f, A, B, c, Q, R)
        lab = lab_f[1:]
        flag = detect_all(nis_f, thr, a.consec, W, whi, wlo)
        if flat_cols:
            flat_f = detect_flat(get_raw(a.fault, zspec, uspec, flat_cols), a.flat_n)
            flag = flag | flat_f
        tp = int(np.sum(flag & (lab == 1)))
        fp = int(np.sum(flag & (lab == 0)))
        fn = int(np.sum(~flag & (lab == 1)))
        tn = int(np.sum(~flag & (lab == 0)))
        acc = (tp + tn) / len(lab) * 100
        hit = np.where(flag & (lab == 1))[0]
        delay = (hit[0] - np.argmax(lab == 1)) * dt if len(hit) and lab.any() else float("nan")
        rec = tp / max(tp + fn, 1) * 100
        print(f"[fault] TP={tp} FP={fp} FN={fn} TN={tn}  recall={rec:.1f}%  akurasi={acc:.1f}%  "
              f"waktu deteksi={delay:.1f} s")
        dets = [("titik", detect(nis_f, thr, a.consec)), ("jendela", detect_window(nis_f, W, whi, wlo))]
        if flat_cols:
            dets.append(("beku", flat_f))
        for nm, fl_ in dets:
            h_ = np.where(fl_ & (lab == 1))[0]
            d_ = (h_[0] - np.argmax(lab == 1)) * dt if len(h_) else float("nan")
            print(f"        detektor {nm:7s}: recall={np.sum(fl_ & (lab == 1)) / max(tp + fn, 1) * 100:.1f}%  "
                  f"FP={int(np.sum(fl_ & (lab == 0)))}  waktu deteksi={d_:.1f} s")

    write_header(out, a.name, zspec, uspec, files, A, B, c, Q, R, thr, a.consec, a.decimate, dt, tau, W, whi, wlo)
    print(f"menulis {out}")


if __name__ == "__main__":
    main()
