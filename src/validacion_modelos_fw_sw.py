"""
Genera test_vectors.h para validar el port a Zephyr.
Replica exactamente el pipeline de entrenamiento (filtrado causal).
"""
import os
import numpy as np
from scipy import signal as sp_signal

def cf(v):
    """Formatea un float como literal C valido (fuerza punto decimal)."""
    s = f"{v:.9g}"
    if not any(c in s for c in '.eEnia'):   # sin punto, exponente, inf ni nan
        s += ".0"
    return s + "f"

FS, WIN_SIZE, N_EMG, N_IMU = 2000, 768, 3, 6
CORR_PAIRS = [(0,1), (0,2), (1,2), (3,4), (3,5), (4,5)]


def build_emg_sos(fs=FS):
    b_n, a_n = sp_signal.iirnotch(50, Q=30, fs=fs)
    sos_notch = sp_signal.tf2sos(b_n, a_n)
    sos_bp    = sp_signal.butter(4, [30, 800], btype='bandpass', fs=fs, output='sos')
    return np.vstack([sos_notch, sos_bp])

EMG_SOS = build_emg_sos()


def apply_emg_filters(emg_raw, sos=EMG_SOS):
    out = np.zeros_like(emg_raw, dtype=float)
    for ch in range(N_EMG):
        out[:, ch] = sp_signal.sosfilt(sos, emg_raw[:, ch].astype(float))
    return out


def load_file(path):
    emg_rows, imu_rows = [], []
    with open(path, 'r') as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith('#'):
                continue
            parts = line.split(',')
            if len(parts) >= 10:
                try:
                    emg_rows.append([float(parts[1]), float(parts[2]), float(parts[3])])
                    imu_rows.append([float(x) for x in parts[4:10]])
                except ValueError:
                    continue
    if not emg_rows:
        return None, None
    return np.array(emg_rows), np.array(imu_rows)


def extract_emg_features(window):
    feats = []
    for ch in range(N_EMG):
        sig = window[:, ch].astype(float)
        sig_std = np.std(sig)
        if sig_std > 1e-8:
            sig_norm = (sig - np.mean(sig)) / sig_std
        else:
            sig_norm = sig
        feats.append(np.mean(np.abs(sig_norm)))
        feats.append(np.std(sig_norm))
        feats.append(np.sqrt(np.mean(sig_norm**2)))
        feats.append(np.sum(np.abs(np.diff(sig_norm))))
        feats.append(float(np.max(sig_norm) - np.min(sig_norm)))
        feats.append(float(np.sum(np.diff(np.sign(sig_norm)) != 0)))
    return feats


def extract_imu_features(window):
    feats = []
    imu = window.astype(float)
    t = np.arange(WIN_SIZE, dtype=float)
    mid = WIN_SIZE // 2
    N = float(WIN_SIZE)
    sum_t, sum_t2 = np.sum(t), np.sum(t**2)
    denom_t = N * sum_t2 - sum_t**2

    for ch in range(N_IMU):
        sig = imu[:, ch]
        feats.append(np.mean(np.abs(sig)))
        feats.append(np.std(sig))
        feats.append(np.sqrt(np.mean(sig**2)))
        feats.append(np.sum(np.abs(np.diff(sig))))
    for ch in range(N_IMU):
        feats.append(float(np.mean(imu[:, ch])))

    for ch in range(N_IMU):
        sig = imu[:, ch]
        feats.append(float(np.max(sig) - np.min(sig)))
        if denom_t > 1e-8:
            slope = (N * np.sum(t * sig) - sum_t * np.sum(sig)) / denom_t
        else:
            slope = 0.0
        feats.append(float(slope))
        e1 = np.mean(sig[:mid]**2)
        e2 = np.mean(sig[mid:]**2)
        feats.append(float(e1 / (e2 + 1e-8)))

    for i, j in CORR_PAIRS:
        xi = imu[:, i] - np.mean(imu[:, i])
        xj = imu[:, j] - np.mean(imu[:, j])
        denom = np.std(xi) * np.std(xj)
        corr = float(np.mean(xi * xj) / denom) if denom > 1e-8 else 0.0
        feats.append(corr)

    return feats



# ── Generación ───────────────────────────────────────────────
# Carpeta con las grabaciones; los nombres de los participantes se anonimizaron.
DATA_DIR = os.environ.get("EMG_DATA_DIR", "data")
WARMUP = 1152

FILES = [
    (f"{DATA_DIR}/subject_01_extension.txt",      20000),
    (f"{DATA_DIR}/subject_02_flexion.txt",        20000),
    (f"{DATA_DIR}/subject_03_GiroIzquierda.txt",  20000),
]

raw_all, feats_all, offsets_all = [], [], []

for path, start in FILES:
    emg_raw, imu_raw = load_file(path)
    s = start - WARMUP
    raw_all.append(np.hstack([emg_raw[s:s+WARMUP+WIN_SIZE],
                              imu_raw[s:s+WARMUP+WIN_SIZE]]))

    # offset DC: media del tramo, como haria calibrate_offsets()
    offsets_all.append(emg_raw[:, :3].mean(axis=0))

    emg_f = apply_emg_filters(emg_raw)
    w_emg = emg_f[start:start+WIN_SIZE]
    w_imu = imu_raw[start:start+WIN_SIZE]
    feats_all.append(extract_emg_features(w_emg) + extract_imu_features(w_imu))

with open("test_vectors.h", "w") as f:
    f.write("#pragma once\n#include <stdint.h>\n\n")
    f.write(f"#define N_TEST_VECTORS {len(FILES)}\n")
    f.write(f"#define TV_WARMUP {WARMUP}\n")
    f.write(f"#define TV_TOTAL  {WARMUP + WIN_SIZE}\n\n")

    f.write("static const float TV_OFFSET[N_TEST_VECTORS][3] = {\n")
    for o in offsets_all:
        f.write("  {" + ",".join(cf(v) for v in o) + "},\n")
    f.write("};\n\n")

    f.write("static const float TV_RAW[N_TEST_VECTORS][TV_TOTAL][9] = {\n")
    for raw in raw_all:
        f.write("{\n")
        for row in raw:
            f.write("  {" + ",".join(cf(v) for v in row) + "},\n")
        f.write("},\n")
    f.write("};\n\n")

    f.write("static const float TV_FEATURES[N_TEST_VECTORS][72] = {\n")
    for ft in feats_all:
        f.write("  {" + ",".join(cf(v) for v in ft) + "},\n")
    f.write("};\n")

print(f"test_vectors.h generado: {len(FILES)} vectores, "
      f"{WARMUP + WIN_SIZE} muestras cada uno")
for (path, start), o in zip(FILES, offsets_all):
    print(f"  {path.split('/')[-1]:30} start={start}  "
          f"offsets=[{o[0]:.1f}, {o[1]:.1f}, {o[2]:.1f}]")