"""
M2 Multi-Sensor Altitude Hold Analysis (Laser MT-06 + Baro BMP388 + Kalman Z)
Inputs:
  Low altitude (< 4.5 m):
    - flight_althold_20261201_150033.csv
    - flight_althold_20261201_151159.csv
    - flight_althold_20261201_152303.csv
    - flight_althold_20261201_150155.csv
    - flight_althold_20261201_150622.csv
  Transition zone (4.5 - 6.0 m Alpha Blending):
    - flight_althold_20261126_135146.csv
    - flight_auto_20261126_142235.csv
    - flight_poshold_20261030_183540.csv
  High altitude (> 6.0 m, Baro only):
    - flight_log_20261105_173143.csv
Outputs:
  - analysis/results/m2_althold_summary.csv
  - analysis/figures/fig_4_3_m2_althold_low_and_transition.png
  - analysis/figures/fig_4_4_m2_althold_baro_high_alt.png
"""
import os
import sys
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from plot_style import (
    LOGS_DIR, RESULTS_DIR, FIGURES_DIR, apply_academic_style,
    C_BLUE, C_ORANGE, C_GREEN, C_RED, C_GRAY, C_AMBER
)

apply_academic_style()

FLIGHTS = [
    ("flight_althold_20261201_150033.csv", [1],    "ALT_HOLD tầm thấp (01/12 #1)",   "Tam_thap (<4.5m)"),
    ("flight_althold_20261201_151159.csv", [1, 2], "ALT_HOLD tầm thấp (01/12 #2)",   "Tam_thap (<4.5m)"),
    ("flight_althold_20261201_152303.csv", [1, 2], "ALT_HOLD tầm thấp (01/12 #3)",   "Tam_thap (<4.5m)"),
    ("flight_althold_20261201_150155.csv", [1, 2], "ALT_HOLD tầm thấp (01/12 #4)",   "Tam_thap (<4.5m)"),
    ("flight_althold_20261201_150622.csv", [1, 2], "ALT_HOLD tầm thấp (01/12 #5)",   "Tam_thap (<4.5m)"),
    ("flight_althold_20261126_135146.csv", [1],    "ALT_HOLD qua vùng 4,5–6 m (26/11)", "Chuyen_tiep (4.5-6m)"),
    ("flight_auto_20261126_142235.csv",    [3],    "AUTO_MISSION qua vùng 4,5–6 m (26/11)", "Chuyen_tiep (4.5-6m)"),
    ("flight_poshold_20261030_183540.csv", [1, 2], "ALT/POS_HOLD vùng 4,5–6 m (30/10)", "Chuyen_tiep (4.5-6m)"),
    ("flight_log_20261105_173143.csv",     [1],    "ALT_HOLD trên 6 m — Áp kế (05/11)", "Tren_6m (>6.0m)"),
]

def run_m2():
    rows = []
    dfs_cache = {}
    for fn, modes, label, regime in FLIGHTS:
        fp = os.path.join(LOGS_DIR, fn)
        df = pd.read_csv(fp)
        dfs_cache[fn] = df
        sub = df[df["flight_mode"].isin(modes)].copy()
        n_mode = len(sub)
        # Locked target altitude mask:
        # For AUTO_MISSION (mode 3): airborne cruise (alt >= 0.40 and target_alt >= 0.50)
        # For ALT_HOLD / POS_HOLD (modes 1,2): airborne (alt >= 0.35), target >= 0.40, throttle in deadband [1420, 1580] us
        if modes == [3]:
            # Exclude takeoff climb & final landing ramp: keep cruise samples after first reaching 90% of cruise target
            # and before final descent begins (consistent with flight_logger.py AUTO_MISSION cruise evaluation)
            tgt_med = sub["target_alt_m"].median()
            reached = sub[sub["alt_m"] >= 0.85 * tgt_med]
            if len(reached) >= 10:
                t_c0, t_c1 = reached["time_s"].iloc[0], reached["time_s"].iloc[-1]
                locked = sub[(sub["time_s"] >= t_c0) & (sub["time_s"] <= t_c1) & (sub["target_alt_m"] >= 0.50)].copy()
            else:
                locked = sub[(sub["alt_m"] >= 0.40) & (sub["target_alt_m"] >= 0.50)].copy()
        else:
            locked = sub[
                (sub["alt_m"] >= 0.35) &
                (sub["target_alt_m"] >= 0.40) &
                (sub["rc_throttle_us"].between(1420, 1580))
            ].copy()

        n_lock = len(locked)
        n_excl = n_mode - n_lock
        # Effective locked duration via positive dt steps <= 1.0 s
        dts = np.diff(locked["time_s"].values)
        dur_lock = float(np.sum(dts[(dts > 0) & (dts < 1.0)])) if len(dts) else 0.0

        err = locked["target_alt_m"] - locked["alt_m"]
        rmse = float(np.sqrt(np.mean(err**2))) if n_lock else np.nan
        max_err = float(np.max(np.abs(err))) if n_lock else np.nan
        mean_err = float(np.mean(err)) if n_lock else np.nan

        # Raw vs Kalman Z difference
        raw_diff = np.abs(locked["alt_m"] - locked["raw_alt_m"])
        raw_diff_rmse = float(np.sqrt(np.mean((locked["alt_m"] - locked["raw_alt_m"])**2))) if n_lock else np.nan
        raw_diff_max  = float(np.max(raw_diff)) if n_lock else np.nan

        # Steady-state error in last 5 s of locked samples
        t_end = locked["time_s"].iloc[-1] if n_lock else 0.0
        last5 = locked[locked["time_s"] >= t_end - 5.0]
        ss_5s = float(np.mean(last5["target_alt_m"] - last5["alt_m"])) if len(last5) else np.nan

        # Sub-band RMSE breakdown
        b_low = locked[locked["alt_m"] < 4.5]
        b_mid = locked[(locked["alt_m"] >= 4.5) & (locked["alt_m"] <= 6.0)]
        b_hi  = locked[locked["alt_m"] > 6.0]

        rmse_low = float(np.sqrt(np.mean((b_low["target_alt_m"] - b_low["alt_m"])**2))) if len(b_low) >= 5 else np.nan
        rmse_mid = float(np.sqrt(np.mean((b_mid["target_alt_m"] - b_mid["alt_m"])**2))) if len(b_mid) >= 5 else np.nan
        rmse_hi  = float(np.sqrt(np.mean((b_hi["target_alt_m"]  - b_hi["alt_m"])**2)))  if len(b_hi)  >= 5 else np.nan

        rows.append({
            "file": fn,
            "label": label,
            "regime": regime,
            "n_mode_total": n_mode,
            "n_locked": n_lock,
            "n_excluded": n_excl,
            "dur_locked_s": round(dur_lock, 1),
            "alt_min_m": round(float(locked["alt_m"].min()), 2),
            "alt_max_m": round(float(locked["alt_m"].max()), 2),
            "raw_alt_max_m": round(float(locked["raw_alt_m"].max()), 2),
            "rmse_z_m": round(rmse, 3),
            "max_abs_err_m": round(max_err, 3),
            "mean_err_m": round(mean_err, 3),
            "ss_5s_err_m": round(ss_5s, 3),
            "raw_vs_kf_rmse_m": round(raw_diff_rmse, 3),
            "raw_vs_kf_max_m": round(raw_diff_max, 2),
            "n_low_lt45": len(b_low),
            "rmse_low_m": round(rmse_low, 3) if not np.isnan(rmse_low) else "",
            "n_mid_45_60": len(b_mid),
            "rmse_mid_m": round(rmse_mid, 3) if not np.isnan(rmse_mid) else "",
            "n_hi_gt60": len(b_hi),
            "rmse_hi_m": round(rmse_hi, 3) if not np.isnan(rmse_hi) else "",
            "pass_m2_le_025m": "DAT" if rmse <= 0.25 else "KHONG_DAT",
        })

    res_df = pd.DataFrame(rows)
    out_csv = os.path.join(RESULTS_DIR, "m2_althold_summary.csv")
    res_df.to_csv(out_csv, index=False, encoding="utf-8-sig")
    print("=== M2 ALTITUDE HOLD SUMMARY ===")
    print(res_df[["label", "n_locked", "dur_locked_s", "alt_max_m", "rmse_z_m", "max_abs_err_m", "n_mid_45_60", "n_hi_gt60", "pass_m2_le_025m"]].to_string(index=False))

    # --- FIGURE 4.3: Low-alt (01/12 #1) + Transition crossing 4.5-6.0 m (26/11 ALT_HOLD) ---
    fig, axes = plt.subplots(2, 2, figsize=(11.8, 6.8))

    # Left: flight_althold_20261201_150033.csv (Low alt < 4.5m)
    d1 = dfs_cache["flight_althold_20261201_150033.csv"]
    t1 = d1["time_s"] - d1["time_s"].iloc[0]
    ax = axes[0, 0]
    ax.plot(t1, d1["raw_alt_m"], color=C_GRAY, lw=1.0, alpha=0.75, label="Độ cao đo thô (m)")
    ax.plot(t1, d1["alt_m"], color=C_BLUE, lw=1.6, label="Độ cao ước lượng Kalman Z (m)")
    ax.plot(t1, d1["target_alt_m"], color=C_RED, lw=1.3, ls="--", label="Độ cao đặt target_alt (m)")
    ax.set_title("(a) Giữ độ cao tầm thấp < 4,5 m (01/12/2026 — 66,4 s)")
    ax.set_ylabel("Độ cao (m)")
    ax.set_xlabel("Thời gian (s)")
    ax.legend(loc="upper right")

    ax = axes[1, 0]
    e1 = d1["target_alt_m"] - d1["alt_m"]
    lock1 = (d1["alt_m"] >= 0.35) & (d1["target_alt_m"] >= 0.40) & (d1["rc_throttle_us"].between(1420, 1580))
    ax.plot(t1, e1, color=C_GRAY, lw=0.8, alpha=0.5, label="Toàn phiên (gồm leo/hạ ga)")
    ax.scatter(t1[lock1], e1[lock1], s=7, color=C_BLUE, label=f"Khóa mục tiêu (RMSE = {res_df.loc[0,'rmse_z_m']:.2f} m)")
    ax.axhline(0.25, color=C_RED, lw=1.2, ls="--", label="Ngưỡng ±0,25 m (M2)")
    ax.axhline(-0.25, color=C_RED, lw=1.2, ls="--")
    ax.axhline(0, color="black", lw=0.7)
    ax.set_title("(b) Sai số bám độ cao e_z(t) tầm thấp (01/12/2026)")
    ax.set_ylabel("Sai số độ cao e_z (m)")
    ax.set_xlabel("Thời gian (s)")
    ax.set_ylim(-0.85, 0.85)
    ax.legend(loc="lower right")

    # Right: flight_althold_20261126_135146.csv (Up to 5.61 m — enters Alpha Blending 4.5-6.0 m)
    d2 = dfs_cache["flight_althold_20261126_135146.csv"]
    t2 = d2["time_s"] - d2["time_s"].iloc[0]
    ax = axes[0, 1]
    ax.axhspan(4.5, 6.0, color="#FFF3CD", alpha=0.7, label="Vùng hòa trộn Alpha Blending (4,5–6,0 m)")
    ax.plot(t2, d2["raw_alt_m"], color=C_GRAY, lw=1.0, alpha=0.75, label="Độ cao đo thô (m)")
    ax.plot(t2, d2["alt_m"], color=C_BLUE, lw=1.6, label="Độ cao ước lượng Kalman Z (m)")
    ax.plot(t2, d2["target_alt_m"], color=C_RED, lw=1.3, ls="--", label="Độ cao đặt target_alt (m)")
    ax.set_title("(c) Bay ALT_HOLD đi vào vùng 4,5–6,0 m (26/11/2026 — 94,0 s)")
    ax.set_ylabel("Độ cao (m)")
    ax.set_xlabel("Thời gian (s)")
    ax.set_ylim(-0.2, 6.4)
    ax.legend(loc="upper left", fontsize=8.2)

    ax = axes[1, 1]
    e2 = d2["target_alt_m"] - d2["alt_m"]
    lock2 = (d2["alt_m"] >= 0.35) & (d2["target_alt_m"] >= 0.40) & (d2["rc_throttle_us"].between(1420, 1580))
    ax.plot(t2, e2, color=C_GRAY, lw=0.8, alpha=0.5, label="Toàn phiên")
    ax.scatter(t2[lock2], e2[lock2], s=7, color=C_GREEN, label=f"Khóa mục tiêu (RMSE = {res_df.loc[5,'rmse_z_m']:.2f} m)")
    ax.axhline(0.25, color=C_RED, lw=1.2, ls="--", label="Ngưỡng ±0,25 m (M2)")
    ax.axhline(-0.25, color=C_RED, lw=1.2, ls="--")
    ax.axhline(0, color="black", lw=0.7)
    ax.set_title("(d) Sai số bám độ cao e_z(t) phiên 26/11/2026")
    ax.set_ylabel("Sai số độ cao e_z (m)")
    ax.set_xlabel("Thời gian (s)")
    ax.set_ylim(-0.85, 0.85)
    ax.legend(loc="lower right")

    fig.tight_layout()
    fig3_path = os.path.join(FIGURES_DIR, "fig_4_3_m2_althold_low_and_transition.png")
    fig.savefig(fig3_path)
    plt.close(fig)

    # --- FIGURE 4.4: High altitude (> 6 m Baro only) + RMSE bar comparison across n = 9 flights ---
    fig, axes = plt.subplots(1, 2, figsize=(12.0, 4.9), gridspec_kw={"width_ratios": [1.05, 1.25]})

    # Left: flight_log_20261105_173143.csv (up to 10.76 m, Baro only)
    d3 = dfs_cache["flight_log_20261105_173143.csv"]
    t3 = d3["time_s"] - d3["time_s"].iloc[0]
    ax = axes[0]
    ax.axhspan(4.5, 6.0, color="#FFF3CD", alpha=0.75, label="Vùng chuyển tiếp (4,5–6,0 m)")
    ax.axhspan(6.0, 11.5, color="#FFEBEE", alpha=0.45, label="Vùng chỉ dùng áp kế (> 6,0 m)")
    ax.plot(t3, d3["raw_alt_m"], color=C_GRAY, lw=1.0, alpha=0.8, label="Độ cao đo thô (m)")
    ax.plot(t3, d3["alt_m"], color=C_BLUE, lw=1.6, label="Ước lượng Kalman Z (m)")
    ax.plot(t3, d3["target_alt_m"], color=C_RED, lw=1.3, ls="--", label="Độ cao đặt (m)")
    ax.set_title("(a) Trường hợp bất lợi > 6 m — Áp kế BMP388 (05/11)")
    ax.set_ylabel("Độ cao (m)")
    ax.set_xlabel("Thời gian (s)")
    ax.set_ylim(-0.3, 11.5)
    ax.legend(loc="upper left", fontsize=8.0)

    # Right: Bar chart of RMSE_z across all n = 9 flights
    ax = axes[1]
    colors = [C_BLUE if r <= 0.25 else C_ORANGE for r in res_df["rmse_z_m"]]
    y = np.arange(len(res_df))
    bars = ax.barh(y, res_df["rmse_z_m"], color=colors, height=0.62)
    ax.axvline(0.25, color=C_RED, lw=1.6, ls="--", label="Ngưỡng chỉ tiêu M2 (0,25 m)")
    ax.axvline(0.35, color=C_AMBER, lw=1.3, ls=":", label="Ngưỡng cảnh báo GCS (0,35 m)")
    for b in bars:
        w = b.get_width()
        ax.text(w + 0.008, b.get_y() + b.get_height()/2, f"{w:.2f} m", va="center", ha="left", fontsize=8.8)
    ax.set_yticks(y)
    ax.set_yticklabels(res_df["label"], fontsize=8.8)
    ax.invert_yaxis()
    ax.set_xlabel("Sai số hiệu dụng độ cao RMSE_z (m)")
    ax.set_title("(b) So sánh RMSE_z qua n = 9 chuyến bay ở ba dải độ cao")
    ax.set_xlim(0, 0.49)
    ax.legend(loc="lower right", fontsize=8.3)

    fig.tight_layout()
    fig4_path = os.path.join(FIGURES_DIR, "fig_4_4_m2_althold_baro_high_alt.png")
    fig.savefig(fig4_path)
    plt.close(fig)
    print(f"Saved M2 outputs: {out_csv}, {fig3_path}, {fig4_path}")

if __name__ == "__main__":
    run_m2()
