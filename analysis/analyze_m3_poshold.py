"""
M3 Outdoor GPS Position Hold Analysis
Inputs:
  Recent firmware cohort (2026-11-20 .. 2026-12-01):
    - flight_poshold_20261126_135404.csv
    - flight_poshold_20261126_134341.csv
    - flight_poshold_20261201_150422.csv
    - flight_poshold_20261201_150241.csv
    - flight_poshold_20261120_150717.csv
  Long-duration outdoor stability cohort (>= 180 s, 2026-10-20 .. 2026-10-30):
    - flight_poshold_20261030_152746.csv
    - flight_poshold_20261020_185737.csv
    - flight_poshold_20261026_194304.csv
    - flight_poshold_20261026_171328.csv
    - flight_poshold_20261030_152058.csv
  Kalman XY vs Raw GPS bench/outdoor reference:
    - Du_Lieu_Kalman_GPS_20261006_172513.csv
Outputs:
  - analysis/results/m3_poshold_summary.csv
  - analysis/results/m3_kalman_gps_ref.csv
  - analysis/figures/fig_4_5_m3_poshold_2d_scatter.png
  - analysis/figures/fig_4_6_m3_poshold_time_and_kalman.png
"""
import os
import sys
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from matplotlib.patches import Circle

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from plot_style import (
    ROOT_DIR, LOGS_DIR, RESULTS_DIR, FIGURES_DIR, apply_academic_style,
    C_BLUE, C_ORANGE, C_GREEN, C_RED, C_GRAY, C_PURPLE, C_TEAL
)

apply_academic_style()

FLIGHTS = [
    ("flight_poshold_20261126_135404.csv", "POS_HOLD 26/11 #1 (174 s)"),
    ("flight_poshold_20261126_134341.csv", "POS_HOLD 26/11 #2 (96 s)"),
    ("flight_poshold_20261201_150422.csv", "POS_HOLD 01/12 #1 (60 s)"),
    ("flight_poshold_20261201_150241.csv", "POS_HOLD 01/12 #2 (34 s)"),
    ("flight_poshold_20261120_150717.csv", "POS_HOLD 20/11 (76 s)"),
    ("flight_poshold_20261030_152746.csv", "POS_HOLD 30/10 #1 (364 s)"),
    ("flight_poshold_20261020_185737.csv", "POS_HOLD 20/10 (336 s)"),
    ("flight_poshold_20261026_194304.csv", "POS_HOLD 26/10 #1 (329 s)"),
    ("flight_poshold_20261026_171328.csv", "POS_HOLD 26/10 #2 (245 s)"),
    ("flight_poshold_20261030_152058.csv", "POS_HOLD 30/10 #2 (248 s)"),
]

def longest_hands_off_segment(df):
    """
    Extract the longest continuous airborne hands-off POS_HOLD segment:
      flight_mode == 2, alt_m >= 0.40 m,
      rc_roll_us in [1450, 1550], rc_pitch_us in [1450, 1550].
    Skip first 2.0 s of segment (braking transition after releasing stick) to measure steady anchor hold.
    Returns (seg_df, n_ph_total, n_excluded_stick_or_ground).
    """
    ph = df[df["flight_mode"] == 2].copy()
    n_ph = len(ph)
    mask = (
        (df["flight_mode"] == 2) &
        (df["alt_m"] >= 0.40) &
        (df["rc_roll_us"].between(1450, 1550)) &
        (df["rc_pitch_us"].between(1450, 1550))
    )
    # Identify contiguous runs where mask is True and dt < 2.0 s
    idx = np.where(mask.values)[0]
    if len(idx) == 0:
        return pd.DataFrame(), n_ph, n_ph
    splits = np.where((np.diff(idx) > 1) | (np.diff(df["time_s"].values[idx]) > 2.0))[0] + 1
    groups = np.split(idx, splits)
    # Pick longest duration group
    best_g = max(groups, key=lambda g: df["time_s"].values[g[-1]] - df["time_s"].values[g[0]])
    seg = df.iloc[best_g].copy()
    # Skip initial 2.0 s braking transient if segment > 12 s
    dur_raw = seg["time_s"].iloc[-1] - seg["time_s"].iloc[0]
    if dur_raw > 12.0:
        t0_brake = seg["time_s"].iloc[0] + 2.0
        seg_steady = seg[seg["time_s"] >= t0_brake].copy()
        if len(seg_steady) >= 15:
            seg = seg_steady
    return seg, n_ph, n_ph - len(seg)

def run_m3():
    rows = []
    segs_cache = {}
    for fn, label in FLIGHTS:
        fp = os.path.join(LOGS_DIR, fn)
        df = pd.read_csv(fp)
        seg, n_ph, n_excl = longest_hands_off_segment(df)
        if len(seg) < 15:
            continue
        dur = float(seg["time_s"].iloc[-1] - seg["time_s"].iloc[0])

        # Anchor = mean centroid of steady hands-off segment (standard dispersion around equilibrium)
        n_bar = seg["pos_north_m"].mean()
        e_bar = seg["pos_east_m"].mean()
        en = seg["pos_north_m"].values - n_bar
        ee = seg["pos_east_m"].values - e_bar
        d_cent = np.sqrt(en**2 + ee**2)

        # Also compute drift relative to entry anchor p(t0)
        d_init = np.sqrt(
            (seg["pos_north_m"].values - seg["pos_north_m"].iloc[0])**2 +
            (seg["pos_east_m"].values  - seg["pos_east_m"].iloc[0])**2
        )

        rmse_2d = float(np.sqrt(np.mean(d_cent**2)))
        cep50   = float(np.percentile(d_cent, 50))
        cep95   = float(np.percentile(d_cent, 95))
        d_max   = float(np.max(d_cent))
        rmse_init = float(np.sqrt(np.mean(d_init**2)))

        # Kalman XY residual vs raw GPS (column pos_error_2d_m from FlightTasks.cpp:907)
        kf_res = seg["pos_error_2d_m"].values
        kf_res_rmse = float(np.sqrt(np.mean(kf_res**2)))

        # GPS quality stats
        sats = seg["gps_sats"].values
        hdop = seg["gps_hdop"].values
        hacc = seg["gps_hacc_m"].values
        spd  = seg["speed_2d_mps"].values
        tilt_max = float(np.sqrt(seg["roll_deg"]**2 + seg["pitch_deg"]**2).max())

        # Pass M3 criteria: RMSE_2D <= 1.5 m (good <= 1.0 m), sats >= 6, hdop < 2.5, 3D-Fix
        cond_gps = (np.min(sats) >= 6) and (np.max(hdop) < 2.5) and (seg["gps_fix"].min() >= 3)
        status = "DAT_TOT" if (rmse_2d <= 1.0 and cond_gps) else ("DAT" if (rmse_2d <= 1.5 and cond_gps) else "KHONG_DAT")

        seg["en_m"] = en
        seg["ee_m"] = ee
        seg["d_cent_m"] = d_cent
        segs_cache[fn] = seg

        rows.append({
            "file": fn,
            "label": label,
            "n_ph_total": n_ph,
            "n_hands_off": len(seg),
            "n_excluded": n_excl,
            "dur_ho_s": round(dur, 1),
            "alt_mean_m": round(float(seg["alt_m"].mean()), 2),
            "rmse_2d_m": round(rmse_2d, 2),
            "cep50_m": round(cep50, 2),
            "cep95_m": round(cep95, 2),
            "max_drift_m": round(d_max, 2),
            "rmse_vs_init_m": round(rmse_init, 2),
            "kf_vs_gps_rmse_m": round(kf_res_rmse, 2),
            "spd_mean_mps": round(float(np.mean(spd)), 2),
            "spd_max_mps": round(float(np.max(spd)), 2),
            "tilt_max_deg": round(tilt_max, 1),
            "sats_mean": round(float(np.mean(sats)), 1),
            "sats_min": int(np.min(sats)),
            "sats_max": int(np.max(sats)),
            "hdop_mean": round(float(np.mean(hdop)), 2),
            "hdop_min": round(float(np.min(hdop)), 2),
            "hdop_max": round(float(np.max(hdop)), 2),
            "hacc_mean_m": round(float(np.mean(hacc)), 2),
            "hacc_min_m": round(float(np.min(hacc)), 2),
            "hacc_max_m": round(float(np.max(hacc)), 2),
            "status_m3": status,
        })

    res_df = pd.DataFrame(rows)
    out_csv = os.path.join(RESULTS_DIR, "m3_poshold_summary.csv")
    res_df.to_csv(out_csv, index=False, encoding="utf-8-sig")
    print("=== M3 POSHOLD HANDS-OFF SUMMARY ===")
    print(res_df[["label", "dur_ho_s", "rmse_2d_m", "cep50_m", "cep95_m", "max_drift_m", "sats_mean", "hdop_mean", "hacc_mean_m", "status_m3"]].to_string(index=False))

    # --- Kalman XY vs Raw GPS bench log (Du_Lieu_Kalman_GPS_20261006_172513.csv) ---
    kfp = os.path.join(ROOT_DIR, "Du_Lieu_Kalman_GPS_20261006_172513.csv")
    kdf = pd.read_csv(kfp)
    # Filter valid GPS lock rows: Num_Sats >= 6 and HDOP > 0
    kval = kdf[(kdf["Num_Sats"] >= 6) & (kdf["HDOP"] > 0)].copy()
    k_excl = len(kdf) - len(kval)
    raw_d = np.sqrt((kval["GPS_North_m"] - kval["GPS_North_m"].mean())**2 +
                    (kval["GPS_East_m"]  - kval["GPS_East_m"].mean())**2)
    kf_d  = np.sqrt((kval["Pos_North_m"] - kval["Pos_North_m"].mean())**2 +
                    (kval["Pos_East_m"]  - kval["Pos_East_m"].mean())**2)
    # High-frequency jitter (sample-to-sample step norm)
    raw_step = np.sqrt(np.diff(kval["GPS_North_m"])**2 + np.diff(kval["GPS_East_m"])**2)
    kf_step  = np.sqrt(np.diff(kval["Pos_North_m"])**2 + np.diff(kval["Pos_East_m"])**2)

    k_summary = pd.DataFrame([{
        "file": "Du_Lieu_Kalman_GPS_20261006_172513.csv",
        "n_total": len(kdf),
        "n_valid_lock": len(kval),
        "n_excluded_no_lock": k_excl,
        "dur_valid_s": round(float(kval["ThoiGian_s"].iloc[-1] - kval["ThoiGian_s"].iloc[0]), 1),
        "sats_mean": round(float(kval["Num_Sats"].mean()), 1),
        "sats_min": int(kval["Num_Sats"].min()),
        "sats_max": int(kval["Num_Sats"].max()),
        "hdop_mean": round(float(kval["HDOP"].mean()), 2),
        "raw_gps_rmse_m": round(float(np.sqrt(np.mean(raw_d**2))), 2),
        "kalman_xy_rmse_m": round(float(np.sqrt(np.mean(kf_d**2))), 2),
        "raw_gps_cep95_m": round(float(np.percentile(raw_d, 95)), 2),
        "kalman_xy_cep95_m": round(float(np.percentile(kf_d, 95)), 2),
        "raw_step_rms_m": round(float(np.sqrt(np.mean(raw_step**2))), 4),
        "kf_step_rms_m": round(float(np.sqrt(np.mean(kf_step**2))), 4),
    }])
    k_csv = os.path.join(RESULTS_DIR, "m3_kalman_gps_ref.csv")
    k_summary.to_csv(k_csv, index=False, encoding="utf-8-sig")
    print("\n=== M3 KALMAN XY VS RAW GPS (STATIC/BENCH 2026-10-06) ===")
    print(k_summary.to_string(index=False))

    # --- FIGURE 4.5: 2D Scatter + CEP50/CEP95 for 3 key recent flights ---
    fig, axes = plt.subplots(1, 3, figsize=(13.2, 4.5))
    plot_files = [
        ("flight_poshold_20261126_135404.csv", "(a) 26/11 #1 — Buông cần 127 s"),
        ("flight_poshold_20261126_134341.csv", "(b) 26/11 #2 — Buông cần 55 s"),
        ("flight_poshold_20261201_150422.csv", "(c) 01/12 #1 — Buông cần 48 s"),
    ]
    for ax, (fn, _) in zip(axes, plot_files):
        seg = segs_cache[fn]
        row = res_df[res_df["file"] == fn].iloc[0]
        dur_s = row["dur_ho_s"]
        ax.plot(seg["ee_m"], seg["en_m"], color=C_BLUE, lw=0.9, alpha=0.55, label="Quỹ đạo bay")
        sc = ax.scatter(seg["ee_m"], seg["en_m"], c=seg["time_s"] - seg["time_s"].iloc[0],
                        cmap="viridis", s=10, zorder=3)
        ax.plot(0, 0, "k+", ms=9, mew=2.0, zorder=5, label="Tâm cân bằng (0, 0)")

        # CEP50, CEP95, and M3 1.0m / 1.5m circles
        c50 = Circle((0, 0), row["cep50_m"], fill=False, ec=C_GREEN, lw=1.5, ls="-",
                     label=f"CEP50 = {row['cep50_m']:.2f} m")
        c95 = Circle((0, 0), row["cep95_m"], fill=False, ec=C_ORANGE, lw=1.6, ls="--",
                     label=f"CEP95 = {row['cep95_m']:.2f} m")
        c15 = Circle((0, 0), 1.5, fill=False, ec=C_RED, lw=1.2, ls=":",
                     label="Ngưỡng M3 (1,50 m)")
        for c in (c50, c95, c15):
            ax.add_patch(c)
        lim = max(1.65, row["max_drift_m"] + 0.25)
        ax.set_xlim(-lim, lim)
        ax.set_ylim(-lim, lim)
        ax.set_aspect("equal", "box")
        ax.set_xlabel("Lệch hướng Đông ΔE (m)")
        ax.set_ylabel("Lệch hướng Bắc ΔN (m)")
        ax.set_title(f"{row['label'].split('(')[0].strip()} ({dur_s:.0f} s)\nRMSE = {row['rmse_2d_m']:.2f} m | Sats = {row['sats_mean']:.0f}, HDOP = {row['hdop_mean']:.2f}")
        ax.legend(loc="lower right", fontsize=7.8)

    fig.tight_layout()
    fig5_path = os.path.join(FIGURES_DIR, "fig_4_5_m3_poshold_2d_scatter.png")
    fig.savefig(fig5_path)
    plt.close(fig)

    # --- FIGURE 4.6: Time series (26/11 #1) + Kalman XY vs Raw GPS + RMSE/CEP95 across n=10 flights ---
    fig, axes = plt.subplots(1, 2, figsize=(12.2, 4.9), gridspec_kw={"width_ratios": [1.05, 1.25]})

    # Left: Radial drift d(t) & hAcc over time for longest recent flight (26/11 #1)
    seg0 = segs_cache["flight_poshold_20261126_135404.csv"]
    row0 = res_df[res_df["file"] == "flight_poshold_20261126_135404.csv"].iloc[0]
    t0 = seg0["time_s"] - seg0["time_s"].iloc[0]
    ax = axes[0]
    ax.plot(t0, seg0["d_cent_m"], color=C_BLUE, lw=1.4, label=f"Sai số ngang d(t) (RMSE = {row0['rmse_2d_m']:.2f} m)")
    ax.plot(t0, seg0["gps_hacc_m"], color=C_GRAY, lw=1.2, ls="--", label=f"Độ chính xác ngang hAcc GPS (TB = {row0['hacc_mean_m']:.2f} m)")
    ax.axhline(1.0, color=C_GREEN, lw=1.3, ls="-.", label="Mức tốt M3 (1,0 m)")
    ax.axhline(1.5, color=C_RED, lw=1.4, ls=":", label="Ngưỡng đạt M3 (1,5 m)")
    ax.set_xlabel("Thời gian buông cần (s)")
    ax.set_ylabel("Khoảng cách / Sai số (m)")
    ax.set_title("(a) Diễn biến sai số giữ vị trí d(t) phiên 26/11 #1")
    ax.set_ylim(0, max(1.75, seg0["d_cent_m"].max() + 0.2))
    ax.legend(loc="upper right", fontsize=8.2)

    # Right: Bar chart RMSE_2D and CEP95 across all n = 10 flights
    ax = axes[1]
    y = np.arange(len(res_df))
    h = 0.36
    b1 = ax.barh(y - h/2, res_df["rmse_2d_m"], height=h, color=C_BLUE, label="RMSE ngang (m)")
    b2 = ax.barh(y + h/2, res_df["cep95_m"],   height=h, color=C_ORANGE, label="CEP95 ngang (m)")
    ax.axvline(1.0, color=C_GREEN, lw=1.3, ls="-.", label="Mức tốt (1,0 m)")
    ax.axvline(1.5, color=C_RED, lw=1.5, ls="--", label="Ngưỡng M3 (1,5 m)")
    for b in b1:
        w = b.get_width()
        ax.text(w + 0.03, b.get_y() + b.get_height()/2, f"{w:.2f}", va="center", ha="left", fontsize=7.8, color=C_BLUE)
    ax.set_yticks(y)
    ax.set_yticklabels(res_df["label"], fontsize=8.5)
    ax.invert_yaxis()
    ax.set_xlabel("Sai số vị trí mặt phẳng ngang (m)")
    ax.set_title("(b) Tổng hợp RMSE và CEP95 qua n = 10 phiên POS_HOLD")
    ax.set_xlim(0, max(res_df["cep95_m"].max() + 0.45, 2.2))
    ax.legend(loc="lower right", fontsize=8.0)

    fig.tight_layout()
    fig6_path = os.path.join(FIGURES_DIR, "fig_4_6_m3_poshold_time_and_kalman.png")
    fig.savefig(fig6_path)
    plt.close(fig)
    print(f"Saved M3 outputs: {out_csv}, {k_csv}, {fig5_path}, {fig6_path}")

if __name__ == "__main__":
    run_m3()
