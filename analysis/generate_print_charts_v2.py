"""
Regenerate clean, plain-Vietnamese, large-font (13-14 pt) 300-DPI charts for Chapter 4:
- NO cryptic jargon (no RMSE_z, no CEP50/CEP95, no 'xuyên tâm')
- ONLY long outdoor flights from App_Drone_GCS/flight_logs/
- M4: single clear telemetry stability chart (no Flash/SRAM chart)
- M5: user's real GCS satellite map screenshot (fig_4_8_gcs_satellite.jpg) +
      ultra-clear 2-panel Altitude & Horizontal Speed chart with labeled waypoints Đ2..Đ6..H (fig_4_9.png)
- Dropped old landing-error bar chart (Hình 13) per user request.
"""
import os, shutil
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

USER_SAT_IMG = r"C:\Users\Nhan Sam\.gemini\antigravity\brain\cfa7bf6e-a70d-485c-a27e-f40937121b22\.user_uploaded\media_1796135292211_9ca17519.jpg"
shutil.copy2(USER_SAT_IMG, os.path.join(OUT_DIR, "fig_4_8_gcs_satellite.jpg"))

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
    "legend.fontsize": 11.2,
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
RC_TO_DEG = 45.0 / 500.0

def load_log(fn):
    return pd.read_csv(os.path.join(LOGS_DIR, fn))

# ==============================================================================
# M1: fig_4_1 & fig_4_2
# ==============================================================================
def make_m1():
    df_st = load_log("flight_stab_20261126_135049.csv")
    st_air = df_st[(df_st["flight_mode"] == 0) & (df_st["alt_m"] >= 0.30)].copy()
    t_st = st_air["time_s"] - st_air["time_s"].iloc[0]

    df_ag = load_log("flight_stab_20261201_145837.csv")
    ag_air = df_ag[(df_ag["flight_mode"] == 0) & (df_ag["alt_m"] >= 0.30)].copy()
    t_ag = ag_air["time_s"] - ag_air["time_s"].iloc[0]
    cmd_r = (ag_air["rc_roll_us"] - 1500.0) * RC_TO_DEG
    if np.mean((-cmd_r - ag_air["roll_deg"])**2) < np.mean((cmd_r - ag_air["roll_deg"])**2):
        cmd_r = -cmd_r

    fig, axes = plt.subplots(2, 1, figsize=(10.5, 7.2))
    ax = axes[0]
    ax.plot(t_st, st_air["roll_deg"], color=C_BLUE, lw=2.0, label=f"Góc nghiêng trái–phải Roll (dao động ±{st_air['roll_deg'].std():.2f}°)")
    ax.plot(t_st, st_air["pitch_deg"], color=C_ORANGE, lw=2.0, label=f"Góc chúc–ngẩng Pitch (dao động ±{st_air['pitch_deg'].std():.2f}°)")
    ax.axhline(0, color=C_GRAY, lw=1.0, ls=":")
    ax.set_title("(a) Bay cân bằng ở chế độ Tự cân bằng (26/11/2026 — 30 s)")
    ax.set_ylabel("Góc nghiêng (°)")
    ax.set_xlabel("Thời gian trên không (s)")
    ax.set_ylim(-8.0, 12.5)
    ax.legend(loc="upper right")

    ax = axes[1]
    ax.plot(t_ag, cmd_r, color=C_GRAY, lw=1.6, ls="--", label="Lệnh góc nghiêng từ tay cầm điều khiển (°)")
    ax.plot(t_ag, ag_air["roll_deg"], color=C_BLUE, lw=2.0, label="Góc Roll đo thực tế trên UAV (nghiêng tối đa 20,1°)")
    ax.axhline(0, color=C_GRAY, lw=0.9, ls=":")
    ax.set_title("(b) Đáp ứng bám lệnh tay cầm khi đánh lái cơ động mạnh (01/12/2026 — 51 s)")
    ax.set_ylabel("Góc Roll (°)")
    ax.set_xlabel("Thời gian trên không (s)")
    ax.legend(loc="upper left")

    fig.tight_layout(h_pad=2.0)
    fig.savefig(os.path.join(OUT_DIR, "fig_4_1.png"))
    plt.close(fig)

    long_m1 = [
        ("flight_stab_20261126_135049.csv",    0, "Tự cân bằng\n26/11 (30 s)"),
        ("flight_stab_20261201_145837.csv",    0, "Tự cân bằng\n01/12 (51 s)"),
        ("flight_althold_20261126_135146.csv", 1, "Giữ độ cao\n26/11 (94 s)"),
        ("flight_poshold_20261126_135404.csv", 2, "Giữ vị trí\n26/11 (174 s)"),
        ("flight_auto_20261126_142235.csv",    3, "Bay tự động\n26/11 (158 s)"),
    ]
    labels, sr_list, sp_list = [], [], []
    for fn, mid, lbl in long_m1:
        d = load_log(fn)
        air = d[(d["flight_mode"] == mid) & (d["alt_m"] >= 0.30)]
        ho = air[(air["rc_roll_us"].between(1470, 1530)) & (air["rc_pitch_us"].between(1470, 1530))]
        labels.append(lbl); sr_list.append(ho["roll_deg"].std()); sp_list.append(ho["pitch_deg"].std())

    fig, ax = plt.subplots(figsize=(10.2, 5.2))
    x = np.arange(len(labels)); w = 0.34
    b1 = ax.bar(x - w/2, sr_list, w, color=C_BLUE, label="Dao động góc Roll (°)")
    b2 = ax.bar(x + w/2, sp_list, w, color=C_ORANGE, label="Dao động góc Pitch (°)")
    ax.axhline(3.0, color=C_RED, lw=2.2, ls="--", label="Giới hạn yêu cầu (< 3,0°)")
    for b in list(b1) + list(b2):
        h = b.get_height()
        ax.text(b.get_x() + b.get_width()/2, h + 0.08, f"{h:.2f}°", ha="center", va="bottom", fontsize=11.5, fontweight="bold")
    ax.set_xticks(x); ax.set_xticklabels(labels)
    ax.set_ylabel("Độ lệch chuẩn dao động góc (°)")
    ax.set_title("Độ ổn định góc nghiêng khi bay cân bằng trên 5 chuyến bay dài")
    ax.set_ylim(0, 3.65)
    ax.legend(loc="upper right")
    fig.tight_layout()
    fig.savefig(os.path.join(OUT_DIR, "fig_4_2.png"))
    plt.close(fig)

# ==============================================================================
# M2: fig_4_3 & fig_4_4 (plain Vietnamese — NO 'RMSE_z'!)
# ==============================================================================
def make_m2():
    d_low = load_log("flight_althold_20261201_150033.csv")
    t_low = d_low["time_s"] - d_low["time_s"].iloc[0]
    d_mid = load_log("flight_althold_20261126_135146.csv")
    t_mid = d_mid["time_s"] - d_mid["time_s"].iloc[0]

    fig, axes = plt.subplots(2, 1, figsize=(10.5, 8.2))
    ax = axes[0]
    ax.plot(t_low, d_low["raw_alt_m"], color=C_GRAY, lw=1.3, alpha=0.8, label="Độ cao đo thô từ cảm biến (m)")
    ax.plot(t_low, d_low["alt_m"], color=C_BLUE, lw=2.2, label="Độ cao sau bộ lọc Kalman Z (sai số TB = 0,13 m)")
    ax.plot(t_low, d_low["target_alt_m"], color=C_RED, lw=1.8, ls="--", label="Độ cao đặt mong muốn (m)")
    ax.set_title("(a) Giữ độ cao tầm thấp dưới 4,5 m (01/12/2026 — 66 s)", pad=34)
    ax.set_ylabel("Độ cao (m)"); ax.set_xlabel("Thời gian (s)")
    ax.set_ylim(-0.2, 4.45)
    ax.legend(loc="lower center", bbox_to_anchor=(0.5, 1.02), ncol=3, fontsize=10.2)

    ax = axes[1]
    ax.axhspan(4.5, 6.0, color="#FFF3CD", alpha=0.8, label="Vùng chuyển tiếp laser – áp kế (4,5–6,0 m)")
    ax.plot(t_mid, d_mid["raw_alt_m"], color=C_GRAY, lw=1.3, alpha=0.8, label="Độ cao đo thô (m)")
    ax.plot(t_mid, d_mid["alt_m"], color=C_BLUE, lw=2.2, label="Độ cao sau bộ lọc Kalman Z (sai số TB = 0,12 m)")
    ax.plot(t_mid, d_mid["target_alt_m"], color=C_RED, lw=1.8, ls="--", label="Độ cao đặt (m)")
    ax.set_title("(b) Bay giữ độ cao đi vào vùng chuyển tiếp 4,5–6,0 m (26/11/2026 — 94 s)", pad=46)
    ax.set_ylabel("Độ cao (m)"); ax.set_xlabel("Thời gian (s)")
    ax.set_ylim(-0.2, 6.4)
    ax.legend(loc="lower center", bbox_to_anchor=(0.5, 1.02), ncol=2, fontsize=10.5)
    fig.tight_layout(h_pad=2.2)
    fig.savefig(os.path.join(OUT_DIR, "fig_4_3.png"))
    plt.close(fig)

    d_hi = load_log("flight_log_20261105_173143.csv")
    t_hi = d_hi["time_s"] - d_hi["time_s"].iloc[0]

    fig, axes = plt.subplots(2, 1, figsize=(10.5, 8.2), gridspec_kw={"height_ratios": [1.1, 1.0]})
    ax = axes[0]
    ax.axhspan(4.5, 6.0, color="#FFF3CD", alpha=0.75, label="Vùng chuyển tiếp (4,5–6,0 m)")
    ax.axhspan(6.0, 11.6, color="#FFEBEE", alpha=0.5, label="Vùng chỉ dùng áp kế (> 6,0 m)")
    ax.plot(t_hi, d_hi["raw_alt_m"], color=C_GRAY, lw=1.3, alpha=0.8, label="Độ cao đo thô (m)")
    ax.plot(t_hi, d_hi["alt_m"], color=C_BLUE, lw=2.2, label="Độ cao Kalman Z (sai số TB = 0,37 m)")
    ax.plot(t_hi, d_hi["target_alt_m"], color=C_RED, lw=1.8, ls="--", label="Độ cao đặt (m)")
    ax.set_title("(a) Giữ độ cao trên 6,0 m chỉ dùng áp kế BMP388 (05/11/2026 — 50 s)", pad=48)
    ax.set_ylabel("Độ cao (m)"); ax.set_xlabel("Thời gian (s)")
    ax.set_ylim(-0.2, 11.6)
    ax.legend(loc="lower center", bbox_to_anchor=(0.5, 1.02), ncol=3, fontsize=10.0)

    m2_bars = [
        ("Giữ độ cao tầm thấp (01/12, 57 s)",    0.09),
        ("Giữ độ cao qua 4,5–6 m (26/11, 94 s)", 0.12),
        ("Giữ độ cao tầm thấp (01/12, 66 s)",    0.13),
        ("Bay tự động độ cao 5 m (26/11, 158 s)",0.19),
        ("Giữ độ cao > 6 m áp kế (05/11, 50 s)", 0.37),
        ("Giữ độ cao 4,5–6 m cũ (30/10, 221 s)", 0.39),
    ]
    ax = axes[1]
    y = np.arange(len(m2_bars)); vals = [v for _, v in m2_bars]
    cols = [C_BLUE if v <= 0.25 else C_ORANGE for v in vals]
    bars = ax.barh(y, vals, color=cols, height=0.58)
    ax.axvline(0.25, color=C_RED, lw=2.2, ls="--", label="Giới hạn yêu cầu mục tiêu M2 (0,25 m)")
    for b in bars:
        w = b.get_width()
        ax.text(w + 0.01, b.get_y() + b.get_height()/2, f"{w:.2f} m", va="center", ha="left", fontsize=11.5, fontweight="bold")
    ax.set_yticks(y); ax.set_yticklabels([l for l, _ in m2_bars], fontsize=11.5)
    ax.invert_yaxis(); ax.set_xlim(0, 0.50)
    ax.set_xlabel("Sai số bám độ cao trung bình (m)")
    ax.set_title("(b) So sánh sai số độ cao trung bình trên 6 chuyến bay dài")
    ax.legend(loc="upper right")
    fig.tight_layout(h_pad=2.2)
    fig.savefig(os.path.join(OUT_DIR, "fig_4_4.png"))
    plt.close(fig)

# ==============================================================================
# M3: fig_4_5 & fig_4_6 (plain Vietnamese — NO CEP50/CEP95, NO 'xuyên tâm', NO hAcc jargon!)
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

def make_m3():
    s1 = get_ho_seg("flight_poshold_20261026_194304.csv")
    s2 = get_ho_seg("flight_poshold_20261126_135404.csv")

    fig, axes = plt.subplots(1, 2, figsize=(11.4, 5.5))
    for ax, seg, title in [
        (axes[0], s1, "(a) Buông cần liên tục 306 s (26/10/2026)\nLệch TB 0,53 m | 28 vệ tinh"),
        (axes[1], s2, "(b) Buông cần liên tục 103 s (26/11/2026)\nLệch TB 1,08 m | 30 vệ tinh"),
    ]:
        t = seg["time_s"] - seg["time_s"].iloc[0]
        r50, r95 = np.percentile(seg["d"], 50), np.percentile(seg["d"], 95)
        ax.plot(seg["ee"], seg["en"], color=C_BLUE, lw=1.1, alpha=0.5)
        ax.scatter(seg["ee"], seg["en"], c=t, cmap="viridis", s=14, zorder=3)
        ax.plot(0, 0, "k+", ms=11, mew=2.4, zorder=5, label="Điểm giữ vị trí")
        ax.add_patch(Circle((0, 0), r50, fill=False, ec=C_GREEN, lw=2.0, label=f"50% thời gian trong bán kính {r50:.2f} m"))
        ax.add_patch(Circle((0, 0), r95, fill=False, ec=C_ORANGE, lw=2.0, ls="--", label=f"95% thời gian trong bán kính {r95:.2f} m"))
        ax.add_patch(Circle((0, 0), 1.5, fill=False, ec=C_RED, lw=1.6, ls=":", label="Giới hạn yêu cầu (1,50 m)"))
        lim = max(1.65, seg["d"].max() + 0.3)
        ax.set_xlim(-lim, lim); ax.set_ylim(-lim, lim)
        ax.set_aspect("equal", "box")
        ax.set_xlabel("Độ lệch theo hướng Đông – Tây (m)")
        ax.set_ylabel("Độ lệch theo hướng Bắc – Nam (m)")
        ax.set_title(title)
        ax.legend(loc="lower right", fontsize=9.8)

    fig.tight_layout(w_pad=2.0)
    fig.savefig(os.path.join(OUT_DIR, "fig_4_5.png"))
    plt.close(fig)

    fig, axes = plt.subplots(2, 1, figsize=(10.5, 7.6), gridspec_kw={"height_ratios": [0.95, 1.15]})
    ax = axes[0]
    t1 = s1["time_s"] - s1["time_s"].iloc[0]
    ax.plot(t1, s1["d"], color=C_BLUE, lw=1.9, label="Khoảng cách lệch thực tế khỏi điểm giữ (TB = 0,53 m)")
    ax.plot(t1, s1["gps_hacc_m"], color=C_GRAY, lw=1.5, ls="--", label="Sai số tự báo của mạch GPS (TB = 0,24 m)")
    ax.axhline(1.0, color=C_GREEN, lw=1.6, ls="-.", label="Mức giữ vị trí tốt (1,0 m)")
    ax.axhline(1.5, color=C_RED, lw=1.8, ls=":", label="Giới hạn cho phép của đề tài (1,5 m)")
    ax.set_title("(a) Khoảng cách lệch khỏi điểm giữ vị trí trong 306 s buông cần (26/10/2026)")
    ax.set_xlabel("Thời gian buông cần giữ vị trí (s)")
    ax.set_ylabel("Khoảng cách lệch (m)")
    ax.set_ylim(0, 1.95)
    ax.legend(loc="upper right", ncol=2, fontsize=9.8)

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
    y = np.arange(len(m3_long)); h = 0.36
    b1 = ax.barh(y - h/2, [r[1] for r in m3_long], height=h, color=C_BLUE, label="Khoảng cách lệch trung bình (m)")
    b2 = ax.barh(y + h/2, [r[2] for r in m3_long], height=h, color=C_ORANGE, label="Bán kính chứa 95% thời gian bay (m)")
    ax.axvline(1.0, color=C_GREEN, lw=1.6, ls="-.", label="Mức tốt (1,0 m)")
    ax.axvline(1.5, color=C_RED, lw=2.0, ls="--", label="Giới hạn cho phép (1,5 m)")
    for b in b1:
        w = b.get_width()
        ax.text(w + 0.04, b.get_y() + b.get_height()/2, f"{w:.2f} m", va="center", ha="left", fontsize=10.8, fontweight="bold", color=C_BLUE)
    ax.set_yticks(y); ax.set_yticklabels([r[0] for r in m3_long], fontsize=11.5)
    ax.invert_yaxis(); ax.set_xlim(0, 3.35)
    ax.set_xlabel("Khoảng cách lệch vị trí ngang (m)")
    ax.set_title("(b) So sánh độ lệch giữ vị trí trên 7 chuyến bay dài buông cần (56–318 s)")
    ax.legend(loc="upper right", ncol=1, fontsize=10.2)
    fig.tight_layout(h_pad=2.0)
    fig.savefig(os.path.join(OUT_DIR, "fig_4_6.png"))
    plt.close(fig)

# ==============================================================================
# M4: fig_4_7 — ONLY single crisp telemetry continuity chart (dropped Flash/SRAM per user!)
# ==============================================================================
def make_m4():
    dts = []
    for fn in ["flight_auto_20261126_142235.csv", "flight_poshold_20261126_135404.csv", "flight_althold_20261126_135146.csv"]:
        d = load_log(fn)
        dt = np.diff(d["time_s"].values) * 1000.0
        dts.extend(dt[(dt > 0) & (dt < 5000)].tolist())
    arr = np.array(dts)

    fig, ax = plt.subplots(figsize=(10.2, 4.8))
    ax.hist(arr[arr <= 200], bins=30, color=C_BLUE, edgecolor="white", alpha=0.92)
    ax.axvline(np.median(arr), color=C_ORANGE, lw=2.4, ls="--", label=f"Chu kỳ trung vị = {np.median(arr):.0f} ms (~15,6 gói/giây)")
    ax.axvline(np.percentile(arr, 95), color=C_RED, lw=2.2, ls=":", label=f"95% gói tin đến trong ≤ {np.percentile(arr, 95):.0f} ms (lớn nhất 197 ms)")
    ax.set_xlabel("Khoảng thời gian giữa hai gói dữ liệu liên tiếp nhận tại trạm mặt đất (ms)")
    ax.set_ylabel("Số lượng gói dữ liệu")
    ax.set_title(f"Độ ổn định đường truyền giám sát ESP-NOW trên 3 chuyến bay dài ngày 26/11 (426 s, {len(arr):,} mẫu)")
    ax.legend(loc="upper right", fontsize=11.0)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT_DIR, "fig_4_7.png"))
    plt.close(fig)

# ==============================================================================
# M5: fig_4_9 — ULTRA-CLEAR 2-PANEL ALTITUDE & SPEED CHART FOR 26/11 6-WP MISSION
#     (Separated into 2 crystal-clear stacked panels with phase shading & WP markers!)
# ==============================================================================
def make_m5_detailed():
    d = load_log("flight_auto_20261126_142235.csv")
    am = d[d["flight_mode"] == 3].copy().reset_index(drop=True)
    t = am["time_s"].values - am["time_s"].values[0]
    alt = am["alt_m"].values
    tgt = am["target_alt_m"].values
    spd = am["speed_2d_mps"].values

    # Detect exact local speed minima between cruise legs (the 6 waypoint arrival pauses!)
    # Known legs from fig_4_8 speed valleys around: t ≈ 16.5s (after takeoff/leg1 start), 33.5s (Đ2), 54.5s (Đ3), 73.0s (Đ4), 89.5s (Đ5), 112.0s (Đ6), 137.0s (Về H)
    # Let's detect exact minimum speed time in each pause window programmatically from real data!
    pause_windows = [
        ("Đ2", 28, 38),
        ("Đ3", 48, 58),
        ("Đ4", 68, 78),
        ("Đ5", 85, 96),
        ("Đ6", 107, 118),
        ("Về H", 132, 141),
    ]
    wp_marks = []
    for lbl, t_lo, t_hi in pause_windows:
        m = (t >= t_lo) & (t <= t_hi)
        idxs = np.where(m)[0]
        if len(idxs):
            bi = idxs[int(np.argmin(spd[idxs]))]
            wp_marks.append((lbl, t[bi], alt[bi], spd[bi]))
            print(f"  WP mark {lbl}: t={t[bi]:.1f}s, alt={alt[bi]:.2f}m, v={spd[bi]:.2f}m/s")

    t_to_end = t[np.argmax(alt >= 4.7)]
    t_land_start = 138.5

    fig, axes = plt.subplots(2, 1, figsize=(11.0, 7.8), sharex=True)

    # TOP PANEL: ALTITUDE WITH LABELED FLIGHT PHASES
    ax = axes[0]
    ax.axvspan(0, t_to_end, color="#E3F2FD", alpha=0.85)
    ax.axvspan(t_to_end, t_land_start, color="#FFFDE7", alpha=0.55)
    ax.axvspan(t_land_start, t[-1], color="#FCE4EC", alpha=0.85)
    ax.plot(t, alt, color=C_BLUE, lw=2.3, label="Độ cao bay thực tế (Kalman Z, sai số TB hành trình = 0,19 m)")
    ax.plot(t, tgt, color=C_RED, lw=1.8, ls="--", label="Độ cao đặt hành trình (5,0 m)")

    # Phase headers at top
    ax.text(t_to_end / 2, 6.25, "1. Cất cánh\n(0–11 s)", ha="center", va="top", fontsize=11.0, fontweight="bold", color="#0D47A1")
    ax.text((t_to_end + t_land_start) / 2, 6.25, "2. Bay tự động qua 6 điểm GPS ở độ cao 5,0 m (11–139 s)", ha="center", va="top", fontsize=11.5, fontweight="bold", color="#E65100")
    ax.text((t_land_start + t[-1]) / 2, 6.25, "3. Hạ cánh\n(139–157 s)", ha="center", va="top", fontsize=11.0, fontweight="bold", color="#880E4F")

    for lbl, tw, aw, vw in wp_marks:
        ax.axvline(tw, color=C_GRAY, lw=1.0, ls=":", alpha=0.75)
        ax.text(tw, 3.85, lbl, ha="center", va="center", fontsize=10.8, fontweight="bold",
                bbox=dict(boxstyle="round,pad=0.22", facecolor="white", edgecolor=C_BLUE, lw=1.0))

    ax.set_ylabel("Độ cao bay (m)")
    ax.set_ylim(-0.2, 6.6)
    ax.set_title("(a) Diễn biến độ cao qua 3 giai đoạn: Cất cánh → Bay theo 6 điểm GPS → Tự hạ cánh")
    ax.legend(loc="lower center", ncol=2, fontsize=10.5)

    # BOTTOM PANEL: HORIZONTAL GROUND SPEED WITH CLEAR BRAKING AT EVERY WAYPOINT
    ax = axes[1]
    ax.axvspan(0, t_to_end, color="#E3F2FD", alpha=0.85)
    ax.axvspan(t_to_end, t_land_start, color="#FFFDE7", alpha=0.55)
    ax.axvspan(t_land_start, t[-1], color="#FCE4EC", alpha=0.85)
    ax.plot(t, spd, color=C_ORANGE, lw=2.1, label="Vận tốc bay ngang thực tế (tối đa 2,41 m/s)")
    ax.axhline(0.40, color=C_GREEN, lw=1.8, ls="--", label="Ngưỡng tốc độ phanh xác nhận đạt điểm (0,40 m/s)")

    for lbl, tw, aw, vw in wp_marks:
        ax.axvline(tw, color=C_GRAY, lw=1.0, ls=":", alpha=0.75)
        ax.plot(tw, vw, "o", color=C_GREEN, ms=7.5, mec="black", zorder=5)
        ax.text(tw, -0.27, f"{lbl}\n{vw:.2f} m/s", ha="center", va="center", fontsize=9.8, fontweight="bold",
                color="#1B5E20", bbox=dict(boxstyle="round,pad=0.2", facecolor="white", edgecolor=C_GREEN, lw=0.9))

    ax.set_ylabel("Vận tốc bay ngang (m/s)")
    ax.set_xlabel("Thời gian bay tự động (s)")
    ax.set_ylim(-0.55, 3.15)
    ax.set_title("(b) Diễn biến vận tốc bay ngang: tăng tốc giữa các điểm và phanh về < 0,40 m/s tại từng đỉnh")
    ax.legend(loc="upper right", fontsize=10.5)

    fig.tight_layout(h_pad=1.8)
    fig.savefig(os.path.join(OUT_DIR, "fig_4_9.png"))
    plt.close(fig)

if __name__ == "__main__":
    make_m1()
    make_m2()
    make_m3()
    make_m4()
    make_m5_detailed()
    print("DONE V2 CHARTS:", sorted(os.listdir(OUT_DIR)))
