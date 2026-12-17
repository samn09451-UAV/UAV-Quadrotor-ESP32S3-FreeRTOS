"""
Generate 9 LARGE-FONT (13-14 pt), print-ready 300 DPI charts for Chapter 4
analyzing ONLY long, substantial outdoor flight logs from App_Drone_GCS/flight_logs/.
Outputs: analysis/figures_print/fig_4_1.png .. fig_4_9.png
"""
import os, sys, json, math
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle

ROOT_DIR = r"d:\FIle_Project\File_DATN\FC_esp32_s3"
LOGS_DIR = os.path.join(ROOT_DIR, "App_Drone_GCS", "flight_logs")
OUT_DIR  = os.path.join(ROOT_DIR, "analysis", "figures_print")
os.makedirs(OUT_DIR, exist_ok=True)

# Print-friendly large-font academic style (readable when scaled to 15.4 cm on A4!)
plt.rcParams.update({
    "font.family": "serif",
    "font.serif": ["Times New Roman", "DejaVu Serif"],
    "font.size": 13.0,
    "axes.titlesize": 14.0,
    "axes.titleweight": "bold",
    "axes.labelsize": 13.0,
    "axes.labelweight": "bold",
    "xtick.labelsize": 12.0,
    "ytick.labelsize": 12.0,
    "legend.fontsize": 11.5,
    "legend.framealpha": 0.94,
    "axes.grid": True,
    "grid.alpha": 0.35,
    "grid.linestyle": "--",
    "axes.spines.top": False,
    "axes.spines.right": False,
    "figure.dpi": 300,
    "savefig.dpi": 300,
    "savefig.bbox": "tight",
    "savefig.facecolor": "white",
})

C_BLUE   = "#1F4E79"
C_ORANGE = "#D95F02"
C_GREEN  = "#2E7D32"
C_RED    = "#C62828"
C_GRAY   = "#546E7A"
C_AMBER  = "#E65100"

RC_TO_DEG = 45.0 / 500.0
METERS_PER_DEG_LAT = 111320.0

def load_log(fn):
    return pd.read_csv(os.path.join(LOGS_DIR, fn))

def unwrap_yaw(arr):
    return ((arr - arr[0] + 180.0) % 360.0) - 180.0

# ==============================================================================
# M1 — FIG 4.1 & FIG 4.2 (LONG FLIGHTS ONLY: >= 30 s)
# ==============================================================================
def make_m1_charts():
    df_st = load_log("flight_stab_20261126_135049.csv")
    st_air = df_st[(df_st["flight_mode"] == 0) & (df_st["alt_m"] >= 0.30)].copy()
    t_st = st_air["time_s"] - st_air["time_s"].iloc[0]

    df_ag = load_log("flight_stab_20261201_145837.csv")
    ag_air = df_ag[(df_ag["flight_mode"] == 0) & (df_ag["alt_m"] >= 0.30)].copy()
    t_ag = ag_air["time_s"] - ag_air["time_s"].iloc[0]
    cmd_r = (ag_air["rc_roll_us"] - 1500.0) * RC_TO_DEG
    if np.mean((-cmd_r - ag_air["roll_deg"])**2) < np.mean((cmd_r - ag_air["roll_deg"])**2):
        cmd_r = -cmd_r

    # FIG 4.1: 2 stacked large plots (crisp 13-14 pt text!)
    fig, axes = plt.subplots(2, 1, figsize=(10.5, 7.2))
    ax = axes[0]
    ax.plot(t_st, st_air["roll_deg"], color=C_BLUE, lw=2.0, label=f"Góc Roll đo (σ = {st_air['roll_deg'].std():.2f}°)")
    ax.plot(t_st, st_air["pitch_deg"], color=C_ORANGE, lw=2.0, label=f"Góc Pitch đo (σ = {st_air['pitch_deg'].std():.2f}°)")
    ax.axhline(0, color=C_GRAY, lw=1.0, ls=":")
    ax.set_title("(a) Bay cân bằng STABILIZE (26/11/2026 — 29,8 s)")
    ax.set_ylabel("Góc nghiêng (°)")
    ax.set_xlabel("Thời gian trên không (s)")
    ax.set_ylim(-9, 10)
    ax.legend(loc="upper right", ncol=2)

    ax = axes[1]
    ax.plot(t_ag, cmd_r, color=C_GRAY, lw=1.6, ls="--", label="Lệnh góc Roll từ tay cầm RC (°)")
    ax.plot(t_ag, ag_air["roll_deg"], color=C_BLUE, lw=2.0, label=f"Góc Roll đo thực tế (đỉnh 20,1°, σ = {ag_air['roll_deg'].std():.2f}°)")
    ax.axhline(0, color=C_GRAY, lw=0.9, ls=":")
    ax.set_title("(b) Đáp ứng bám lệnh trục Roll khi cơ động mạnh (01/12/2026 — 50,6 s)")
    ax.set_ylabel("Góc Roll (°)")
    ax.set_xlabel("Thời gian trên không (s)")
    ax.legend(loc="upper left")

    fig.tight_layout(h_pad=2.0)
    fig.savefig(os.path.join(OUT_DIR, "fig_4_1.png"))
    plt.close(fig)

    # FIG 4.2: Clean bar chart across 5 LONG flights (hands-off steady σ_Roll, σ_Pitch)
    long_m1 = [
        ("flight_stab_20261126_135049.csv",    0, "STABILIZE\n26/11 (30 s)"),
        ("flight_stab_20261201_145837.csv",    0, "STABILIZE\n01/12 (51 s)"),
        ("flight_althold_20261126_135146.csv", 1, "ALT_HOLD\n26/11 (94 s)"),
        ("flight_poshold_20261126_135404.csv", 2, "POS_HOLD\n26/11 (174 s)"),
        ("flight_auto_20261126_142235.csv",    3, "AUTO_MISSION\n26/11 (158 s)"),
    ]
    labels, sr_list, sp_list = [], [], []
    for fn, mid, lbl in long_m1:
        d = load_log(fn)
        air = d[(d["flight_mode"] == mid) & (d["alt_m"] >= 0.30)]
        ho = air[(air["rc_roll_us"].between(1470, 1530)) & (air["rc_pitch_us"].between(1470, 1530))]
        labels.append(lbl)
        sr_list.append(ho["roll_deg"].std())
        sp_list.append(ho["pitch_deg"].std())

    fig, ax = plt.subplots(figsize=(10.2, 5.2))
    x = np.arange(len(labels))
    w = 0.34
    b1 = ax.bar(x - w/2, sr_list, w, color=C_BLUE, label="Độ lệch chuẩn σ Roll (°)")
    b2 = ax.bar(x + w/2, sp_list, w, color=C_ORANGE, label="Độ lệch chuẩn σ Pitch (°)")
    ax.axhline(3.0, color=C_RED, lw=2.2, ls="--", label="Ngưỡng chỉ tiêu M1 (< 3,0°)")
    for b in list(b1) + list(b2):
        h = b.get_height()
        ax.text(b.get_x() + b.get_width()/2, h + 0.08, f"{h:.2f}°", ha="center", va="bottom", fontsize=11.5, fontweight="bold")
    ax.set_xticks(x)
    ax.set_xticklabels(labels)
    ax.set_ylabel("Độ lệch chuẩn dao động góc (°)")
    ax.set_title("Độ ổn định tư thế khi bay cân bằng trên 5 chuyến bay dài")
    ax.set_ylim(0, 3.65)
    ax.legend(loc="upper right")
    fig.tight_layout()
    fig.savefig(os.path.join(OUT_DIR, "fig_4_2.png"))
    plt.close(fig)

# ==============================================================================
# M2 — FIG 4.3 & FIG 4.4 (LONG FLIGHTS ONLY: >= 49 s)
# ==============================================================================
def make_m2_charts():
    d_low = load_log("flight_althold_20261201_150033.csv")
    t_low = d_low["time_s"] - d_low["time_s"].iloc[0]
    d_mid = load_log("flight_althold_20261126_135146.csv")
    t_mid = d_mid["time_s"] - d_mid["time_s"].iloc[0]

    # FIG 4.3: 2 stacked large plots
    fig, axes = plt.subplots(2, 1, figsize=(10.5, 7.4))
    ax = axes[0]
    ax.plot(t_low, d_low["raw_alt_m"], color=C_GRAY, lw=1.3, alpha=0.8, label="Độ cao đo thô (m)")
    ax.plot(t_low, d_low["alt_m"], color=C_BLUE, lw=2.2, label="Ước lượng Kalman Z (RMSE = 0,13 m)")
    ax.plot(t_low, d_low["target_alt_m"], color=C_RED, lw=1.8, ls="--", label="Độ cao đặt (m)")
    ax.set_title("(a) Giữ độ cao tầm thấp < 4,5 m (01/12/2026 — 66,4 s)")
    ax.set_ylabel("Độ cao (m)")
    ax.set_xlabel("Thời gian (s)")
    ax.legend(loc="upper left")

    ax = axes[1]
    ax.axhspan(4.5, 6.0, color="#FFF3CD", alpha=0.8, label="Vùng hòa trộn laser–áp kế (4,5–6,0 m)")
    ax.plot(t_mid, d_mid["raw_alt_m"], color=C_GRAY, lw=1.3, alpha=0.8, label="Độ cao đo thô (m)")
    ax.plot(t_mid, d_mid["alt_m"], color=C_BLUE, lw=2.2, label="Ước lượng Kalman Z (RMSE = 0,12 m)")
    ax.plot(t_mid, d_mid["target_alt_m"], color=C_RED, lw=1.8, ls="--", label="Độ cao đặt (m)")
    ax.set_title("(b) Bay ALT_HOLD đi vào vùng chuyển tiếp 4,5–6,0 m (26/11/2026 — 94,0 s)")
    ax.set_ylabel("Độ cao (m)")
    ax.set_xlabel("Thời gian (s)")
    ax.set_ylim(-0.2, 6.4)
    ax.legend(loc="upper left", ncol=2, fontsize=10.8)

    fig.tight_layout(h_pad=2.0)
    fig.savefig(os.path.join(OUT_DIR, "fig_4_3.png"))
    plt.close(fig)

    # FIG 4.4: 2 stacked large plots: Top = > 6m Baro (05/11), Bottom = RMSE bar of 6 long flights
    d_hi = load_log("flight_log_20261105_173143.csv")
    t_hi = d_hi["time_s"] - d_hi["time_s"].iloc[0]

    fig, axes = plt.subplots(2, 1, figsize=(10.5, 7.6), gridspec_kw={"height_ratios": [1.05, 1.0]})
    ax = axes[0]
    ax.axhspan(4.5, 6.0, color="#FFF3CD", alpha=0.75, label="Vùng chuyển tiếp (4,5–6,0 m)")
    ax.axhspan(6.0, 11.6, color="#FFEBEE", alpha=0.5, label="Vùng chỉ dùng áp kế (> 6,0 m)")
    ax.plot(t_hi, d_hi["raw_alt_m"], color=C_GRAY, lw=1.3, alpha=0.8, label="Đo thô (m)")
    ax.plot(t_hi, d_hi["alt_m"], color=C_BLUE, lw=2.2, label="Kalman Z (RMSE = 0,37 m)")
    ax.plot(t_hi, d_hi["target_alt_m"], color=C_RED, lw=1.8, ls="--", label="Độ cao đặt (m)")
    ax.set_title("(a) Giữ độ cao trên 6,0 m chỉ dùng áp kế BMP388 (05/11/2026 — 49,6 s)")
    ax.set_ylabel("Độ cao (m)")
    ax.set_xlabel("Thời gian (s)")
    ax.set_ylim(-0.2, 11.6)
    ax.legend(loc="upper left", ncol=2, fontsize=10.5)

    # 6 long flights >= 49 s
    m2_bars = [
        ("ALT_HOLD tầm thấp (01/12, 57 s)",    0.09),
        ("ALT_HOLD qua 4,5–6 m (26/11, 94 s)", 0.12),
        ("ALT_HOLD tầm thấp (01/12, 66 s)",    0.13),
        ("AUTO hành trình 5 m (26/11, 158 s)", 0.19),
        ("ALT_HOLD > 6 m áp kế (05/11, 50 s)", 0.37),
        ("ALT/POS 4,5–6 m cũ (30/10, 221 s)",  0.39),
    ]
    ax = axes[1]
    y = np.arange(len(m2_bars))
    vals = [v for _, v in m2_bars]
    cols = [C_BLUE if v <= 0.25 else C_ORANGE for v in vals]
    bars = ax.barh(y, vals, color=cols, height=0.58)
    ax.axvline(0.25, color=C_RED, lw=2.2, ls="--", label="Ngưỡng chỉ tiêu M2 (0,25 m)")
    for b in bars:
        w = b.get_width()
        ax.text(w + 0.01, b.get_y() + b.get_height()/2, f"{w:.2f} m", va="center", ha="left", fontsize=11.5, fontweight="bold")
    ax.set_yticks(y)
    ax.set_yticklabels([l for l, _ in m2_bars], fontsize=11.5)
    ax.invert_yaxis()
    ax.set_xlim(0, 0.48)
    ax.set_xlabel("Sai số hiệu dụng độ cao RMSE (m)")
    ax.set_title("(b) So sánh sai số bám độ cao trên 6 chuyến bay dài (≥ 50 s)")
    ax.legend(loc="lower right")

    fig.tight_layout(h_pad=2.0)
    fig.savefig(os.path.join(OUT_DIR, "fig_4_4.png"))
    plt.close(fig)

# ==============================================================================
# M3 — FIG 4.5 & FIG 4.6 (LONG HANDS-OFF FLIGHTS ONLY: >= 55 s)
# ==============================================================================
def get_ho_seg(fn):
    df = load_log(fn)
    mask = (df["flight_mode"] == 2) & (df["alt_m"] >= 0.40) & (df["rc_roll_us"].between(1450, 1550)) & (df["rc_pitch_us"].between(1450, 1550))
    idx = np.where(mask.values)[0]
    splits = np.where((np.diff(idx) > 1) | (np.diff(df["time_s"].values[idx]) > 2.0))[0] + 1
    best_g = max(np.split(idx, splits), key=lambda g: df["time_s"].values[g[-1]] - df["time_s"].values[g[0]])
    seg = df.iloc[best_g].copy()
    seg = seg[seg["time_s"] >= seg["time_s"].iloc[0] + 2.0].copy()
    seg["en"] = seg["pos_north_m"] - seg["pos_north_m"].mean()
    seg["ee"] = seg["pos_east_m"]  - seg["pos_east_m"].mean()
    seg["d"]  = np.sqrt(seg["en"]**2 + seg["ee"]**2)
    return seg

def make_m3_charts():
    s1 = get_ho_seg("flight_poshold_20261026_194304.csv") # 306 s, RMSE=0.53 m
    s2 = get_ho_seg("flight_poshold_20261126_135404.csv") # 103 s, RMSE=1.08 m

    # FIG 4.5: 2 LARGE side-by-side 2D scatter plots (super clear text!)
    fig, axes = plt.subplots(1, 2, figsize=(11.2, 5.4))
    for ax, seg, title in [
        (axes[0], s1, "(a) Phiên dài 306 s (26/10/2026)\nRMSE = 0,53 m | 28 vệ tinh, HDOP 0,67"),
        (axes[1], s2, "(b) Phiên mới 103 s (26/11/2026)\nRMSE = 1,08 m | 30 vệ tinh, HDOP 0,91"),
    ]:
        t = seg["time_s"] - seg["time_s"].iloc[0]
        cep50, cep95 = np.percentile(seg["d"], 50), np.percentile(seg["d"], 95)
        ax.plot(seg["ee"], seg["en"], color=C_BLUE, lw=1.1, alpha=0.5)
        ax.scatter(seg["ee"], seg["en"], c=t, cmap="viridis", s=14, zorder=3)
        ax.plot(0, 0, "k+", ms=11, mew=2.4, zorder=5, label="Tâm cân bằng")
        ax.add_patch(Circle((0, 0), cep50, fill=False, ec=C_GREEN, lw=2.0, label=f"CEP50 = {cep50:.2f} m"))
        ax.add_patch(Circle((0, 0), cep95, fill=False, ec=C_ORANGE, lw=2.0, ls="--", label=f"CEP95 = {cep95:.2f} m"))
        ax.add_patch(Circle((0, 0), 1.5,   fill=False, ec=C_RED, lw=1.6, ls=":", label="Ngưỡng M3 (1,50 m)"))
        lim = max(1.65, seg["d"].max() + 0.3)
        ax.set_xlim(-lim, lim); ax.set_ylim(-lim, lim)
        ax.set_aspect("equal", "box")
        ax.set_xlabel("Lệch hướng Đông ΔE (m)")
        ax.set_ylabel("Lệch hướng Bắc ΔN (m)")
        ax.set_title(title)
        ax.legend(loc="lower right", fontsize=10.5)

    fig.tight_layout(w_pad=2.0)
    fig.savefig(os.path.join(OUT_DIR, "fig_4_5.png"))
    plt.close(fig)

    # FIG 4.6: 2 stacked large plots — Top: d(t) over 306 s; Bottom: Bar RMSE & CEP95 of 7 LONG flights (>=56 s)
    fig, axes = plt.subplots(2, 1, figsize=(10.5, 7.6), gridspec_kw={"height_ratios": [0.95, 1.15]})
    ax = axes[0]
    t1 = s1["time_s"] - s1["time_s"].iloc[0]
    ax.plot(t1, s1["d"], color=C_BLUE, lw=1.8, label="Sai số xuyên tâm d(t) (RMSE = 0,53 m)")
    ax.plot(t1, s1["gps_hacc_m"], color=C_GRAY, lw=1.5, ls="--", label="Độ chính xác GPS hAcc (TB = 0,24 m)")
    ax.axhline(1.0, color=C_GREEN, lw=1.6, ls="-.", label="Mức tốt M3 (1,0 m)")
    ax.axhline(1.5, color=C_RED, lw=1.8, ls=":", label="Ngưỡng đạt M3 (1,5 m)")
    ax.set_title("(a) Diễn biến sai số giữ vị trí buông cần liên tục 306 s (26/10/2026)")
    ax.set_xlabel("Thời gian buông cần (s)")
    ax.set_ylabel("Sai số ngang (m)")
    ax.set_ylim(0, 1.85)
    ax.legend(loc="upper right", ncol=2, fontsize=10.5)

    m3_long = [
        ("26/10 #1 (306 s)", 0.53, 0.97),
        ("30/10 #1 (243 s)", 0.56, 1.04),
        ("30/10 #2 (78 s)",  0.59, 1.23),
        ("26/10 #2 (134 s)", 0.61, 0.99),
        ("26/11 #1 (103 s)", 1.08, 2.37),
        ("26/11 #2 (56 s)",  1.20, 2.35),
        ("20/10 (318 s)",    1.70, 2.90),
    ]
    ax = axes[1]
    y = np.arange(len(m3_long))
    h = 0.36
    b1 = ax.barh(y - h/2, [r[1] for r in m3_long], height=h, color=C_BLUE, label="RMSE ngang (m)")
    b2 = ax.barh(y + h/2, [r[2] for r in m3_long], height=h, color=C_ORANGE, label="CEP95 ngang (m)")
    ax.axvline(1.0, color=C_GREEN, lw=1.6, ls="-.", label="Mức tốt (1,0 m)")
    ax.axvline(1.5, color=C_RED, lw=2.0, ls="--", label="Ngưỡng đạt M3 (1,5 m)")
    for b in b1:
        w = b.get_width()
        ax.text(w + 0.04, b.get_y() + b.get_height()/2, f"{w:.2f} m", va="center", ha="left", fontsize=10.8, fontweight="bold", color=C_BLUE)
    ax.set_yticks(y)
    ax.set_yticklabels([r[0] for r in m3_long], fontsize=11.5)
    ax.invert_yaxis()
    ax.set_xlim(0, 3.35)
    ax.set_xlabel("Sai số vị trí mặt phẳng ngang (m)")
    ax.set_title("(b) Tổng hợp RMSE và CEP95 trên 7 chuyến bay dài buông cần (56–318 s)")
    ax.legend(loc="lower right", ncol=2, fontsize=10.5)

    fig.tight_layout(h_pad=2.0)
    fig.savefig(os.path.join(OUT_DIR, "fig_4_6.png"))
    plt.close(fig)

# ==============================================================================
# M4 — FIG 4.7 (MEMORY FOOTPRINT + TELEMETRY Δt ON LONG FLIGHTS)
# ==============================================================================
def make_m4_chart():
    dts = []
    for fn in ["flight_auto_20261126_142235.csv", "flight_poshold_20261126_135404.csv", "flight_althold_20261126_135146.csv"]:
        d = load_log(fn)
        dt = np.diff(d["time_s"].values) * 1000.0
        dts.extend(dt[(dt > 0) & (dt < 5000)].tolist())
    arr = np.array(dts)

    fig, axes = plt.subplots(2, 1, figsize=(10.5, 7.2), gridspec_kw={"height_ratios": [0.85, 1.15]})
    ax = axes[0]
    y = np.arange(2)
    pct_main  = [80.0, 14.9]
    pct_stack = [0.0,  10.0]
    pct_free  = [20.0, 75.1]
    ax.barh(y, pct_main,  color=C_BLUE,   height=0.48, label="Mã firmware / Biến toàn cục")
    ax.barh(y, pct_stack, left=pct_main,  color=C_ORANGE, height=0.48, label="Ngăn xếp 7 tác vụ FreeRTOS (32 KB)")
    ax.barh(y, pct_free,  left=[m+s for m,s in zip(pct_main, pct_stack)], color="#CFD8DC", height=0.48, label="Bộ nhớ trống dự phòng")
    ax.text(40, 0, "1.024 KB (80,0%)", ha="center", va="center", color="white", fontweight="bold", fontsize=12)
    ax.text(90, 0, "256 KB\n(20%)", ha="center", va="center", color="#263238", fontsize=11)
    ax.text(7.5, 1, "14,9%", ha="center", va="center", color="white", fontweight="bold", fontsize=11)
    ax.text(19.9, 1, "10%", ha="center", va="center", color="white", fontweight="bold", fontsize=11)
    ax.text(62.5, 1, "Còn trống 240 KB (75,1%)", ha="center", va="center", color="#263238", fontweight="bold", fontsize=11.5)
    ax.set_yticks(y)
    ax.set_yticklabels(["Flash\n(1.280 KB)", "SRAM\n(320 KB)"])
    ax.invert_yaxis()
    ax.set_xlim(0, 100)
    ax.set_xlabel("Tỷ lệ chiếm dụng bộ nhớ (%)")
    ax.set_title("(a) Tài nguyên Flash và SRAM sau biên dịch trên ESP32-S3")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.24), ncol=3, fontsize=10.8)

    ax = axes[1]
    ax.hist(arr[arr <= 200], bins=30, color=C_BLUE, edgecolor="white", alpha=0.9)
    ax.axvline(np.median(arr), color=C_ORANGE, lw=2.2, ls="--", label=f"Trung vị = {np.median(arr):.0f} ms")
    ax.axvline(np.percentile(arr, 95), color=C_RED, lw=2.0, ls=":", label=f"Phân vị 95 = {np.percentile(arr, 95):.0f} ms (max 197 ms)")
    ax.set_xlabel("Khoảng cách thời gian giữa 2 mẫu ghi CSV liên tiếp Δt (ms)")
    ax.set_ylabel("Số lượng mẫu")
    ax.set_title(f"(b) Phân bố chu kỳ ghi telemetry trên 3 chuyến bay dài ngày 26/11 (n = {len(arr):,}, 0 khoảng > 250 ms)")
    ax.legend(loc="upper right")

    fig.tight_layout(h_pad=2.8)
    fig.savefig(os.path.join(OUT_DIR, "fig_4_7.png"))
    plt.close(fig)

# ==============================================================================
# M5 — FIG 4.8 & FIG 4.9 (LONG AUTO_MISSION FLIGHTS ONLY: >= 70 s)
# ==============================================================================
def make_m5_charts():
    d = load_log("flight_auto_20261126_142235.csv")
    am = d[d["flight_mode"] == 3].copy()
    t = am["time_s"].values - am["time_s"].values[0]

    # FIG 4.8: Top = Large 2D Trajectory (182.1 m), Bottom = Altitude & Ground Speed
    fig, axes = plt.subplots(2, 1, figsize=(10.5, 8.6), gridspec_kw={"height_ratios": [1.25, 0.95]})

    ax = axes[0]
    sc = ax.scatter(am["pos_east_m"], am["pos_north_m"], c=t, cmap="plasma", s=14, zorder=3)
    ax.plot(am["pos_east_m"], am["pos_north_m"], color=C_GRAY, lw=0.9, alpha=0.5, zorder=2)
    ax.plot(0, 0, "g^", ms=13, mec="black", zorder=6, label="Điểm gốc Home (0, 0)")
    ax.plot(am["pos_east_m"].iloc[-1], am["pos_north_m"].iloc[-1], "r*", ms=15, mec="black", zorder=6,
            label="Điểm hạ cánh (cách Home 0,56 m)")
    ax.add_patch(Circle((0, 0), 1.0, fill=False, ec=C_RED, lw=1.8, ls="--", label="Ngưỡng hạ cánh M5 (1,0 m)"))
    cbar = fig.colorbar(sc, ax=ax, fraction=0.04, pad=0.02)
    cbar.set_label("Thời gian bay (s)")
    ax.set_aspect("equal", "box")
    ax.set_xlabel("Tọa độ Đông East (m)")
    ax.set_ylabel("Tọa độ Bắc North (m)")
    ax.set_title("(a) Quỹ đạo 2D bay tự hành khép kín ngày 26/11 (182,1 m — 157 s)")
    ax.legend(loc="center", fontsize=10.5)

    ax = axes[1]
    ax.axhspan(4.5, 6.0, color="#FFF3CD", alpha=0.65, label="Vùng 4,5–6,0 m")
    ax.plot(t, am["alt_m"], color=C_BLUE, lw=2.2, label="Độ cao Kalman Z (RMSE = 0,19 m)")
    ax.plot(t, am["target_alt_m"], color=C_RED, lw=1.6, ls="--", label="Độ cao đặt 5,0 m")
    ax.set_ylabel("Độ cao (m)", color=C_BLUE)
    ax.set_xlabel("Thời gian bay tự hành (s)")
    ax.set_ylim(-0.2, 6.5)
    ax2 = ax.twinx()
    ax2.spines["top"].set_visible(False)
    ax2.plot(t, am["speed_2d_mps"], color=C_ORANGE, lw=1.6, alpha=0.85, label="Vận tốc ngang (max 2,41 m/s)")
    ax2.axhline(0.40, color=C_GREEN, lw=1.3, ls=":", label="Ngưỡng đạt điểm (0,40 m/s)")
    ax2.set_ylabel("Vận tốc ngang (m/s)", color=C_ORANGE)
    ax2.set_ylim(0, 3.0)
    ax.set_title("(b) Diễn biến độ cao và vận tốc hành trình qua 6 đoạn bay tự hành")
    l1, lb1 = ax.get_legend_handles_labels()
    l2, lb2 = ax2.get_legend_handles_labels()
    ax.legend(l1 + l2, lb1 + lb2, loc="upper center", bbox_to_anchor=(0.5, -0.22), ncol=3, fontsize=10.2)

    fig.tight_layout(h_pad=2.0)
    fig.savefig(os.path.join(OUT_DIR, "fig_4_8.png"))
    plt.close(fig)

    # FIG 4.9: 2 stacked large plots — Top = Planned 2.json vs 3 long flights (20/11); Bottom = Landing error across 6 long completed flights
    with open(os.path.join(ROOT_DIR, "App_Drone_GCS", "2.json"), "r", encoding="utf-8") as f:
        m2 = json.load(f)
    rlat, rlon = m2["home"]["lat"], m2["home"]["lon"]
    wps = []
    for it in m2["items"]:
        wn = (it["lat"] - rlat) * METERS_PER_DEG_LAT
        we = (it["lon"] - rlon) * METERS_PER_DEG_LAT * math.cos(math.radians(rlat))
        wps.append((it["seq"], it["command"], wn, we, it["radius"]))

    fig, axes = plt.subplots(1, 2, figsize=(12.2, 5.8), gridspec_kw={"width_ratios": [1.05, 1.15]})
    ax = axes[0]
    ax.plot([w[3] for w in wps], [w[2] for w in wps], "k--o", lw=1.8, ms=8, mfc="yellow", mec="black", zorder=5, label="Lộ trình đặt (2.json)")
    for seq, cmd, wn, we, rad in wps:
        if cmd == "WAYPOINT":
            ax.add_patch(Circle((we, wn), rad, fill=False, ec=C_GRAY, lw=1.0, ls=":"))
            ax.annotate(f"WP{seq}", (we, wn), xytext=(5, 5), textcoords="offset points", fontsize=11, fontweight="bold")
    for fn, col, lbl in [
        ("flight_poshold_20261120_160103.csv", C_GREEN,  "20/11 16:01 (đáp 0,59 m)"),
        ("flight_log_20261120_155011.csv",     C_ORANGE, "20/11 15:50 (đáp 0,56 m)"),
        ("flight_log_20261120_170703.csv",     C_BLUE,   "20/11 17:07 (đáp 3,82 m)"),
    ]:
        am = load_log(fn)
        am = am[am["flight_mode"] == 3]
        lc = np.where(am["kalman_lat"].values != 0, am["kalman_lat"].values, am["lat"].values)
        lo = np.where(am["kalman_lon"].values != 0, am["kalman_lon"].values, am["lon"].values)
        fn_N = (lc - rlat) * METERS_PER_DEG_LAT
        fn_E = (lo - rlon) * METERS_PER_DEG_LAT * math.cos(math.radians(rlat))
        ax.plot(fn_E, fn_N, color=col, lw=1.8, alpha=0.9, label=lbl)
    ax.set_aspect("equal", "box")
    ax.set_ylim(-15.8, 3.2)
    ax.set_xlabel("Tọa độ Đông East (m)")
    ax.set_ylabel("Tọa độ Bắc North (m)")
    ax.set_title("(a) Đối chiếu lộ trình 2.json (20/11)")
    ax.legend(loc="lower left", fontsize=9.8)

    ax = axes[1]
    land_bars = [
        ("26/11 chính (157 s, 182 m)", 0.56),
        ("20/11 #3 (70 s, 47 m)",      0.56),
        ("20/11 #2 (108 s, 64 m)",     0.59),
        ("20/11 #4 (147 s, 37 m)",     3.82),
        ("20/11 #5 (79 s, 47 m)",      5.53),
        ("20/11 #6 (71 s, 42 m)",      5.93),
    ]
    y = np.arange(len(land_bars))
    vals = [v for _, v in land_bars]
    cols = [C_GREEN if v <= 1.0 else C_ORANGE for v in vals]
    bars = ax.barh(y, vals, color=cols, height=0.55)
    ax.axvline(1.0, color=C_RED, lw=2.2, ls="--", label="Ngưỡng hạ cánh M5 (1,0 m)")
    for b in bars:
        w = b.get_width()
        ax.text(w + 0.12, b.get_y() + b.get_height()/2, f"{w:.2f} m", va="center", ha="left", fontsize=11.5, fontweight="bold")
    ax.set_yticks(y)
    ax.set_yticklabels([l for l, _ in land_bars], fontsize=11.0)
    ax.invert_yaxis()
    ax.set_xlim(0, 7.2)
    ax.set_xlabel("Sai số khoảng cách hạ cánh so với Home (m)")
    ax.set_title("(b) Sai số hạ cánh trên 6 chuyến dài hoàn tất")
    ax.legend(loc="lower right", fontsize=10.8)

    fig.tight_layout(w_pad=1.8)
    fig.savefig(os.path.join(OUT_DIR, "fig_4_9.png"))
    plt.close(fig)

if __name__ == "__main__":
    make_m1_charts()
    make_m2_charts()
    make_m3_charts()
    make_m4_chart()
    make_m5_charts()
    print("ALL 9 PRINT-READY BIG-FONT CHARTS GENERATED:", sorted(os.listdir(OUT_DIR)))
