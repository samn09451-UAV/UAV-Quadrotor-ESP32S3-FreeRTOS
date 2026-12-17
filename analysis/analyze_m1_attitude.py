"""
M1 Attitude & Stability Analysis
Inputs:
  - App_Drone_GCS/flight_logs/flight_stab_20261126_134739.csv
  - App_Drone_GCS/flight_logs/flight_stab_20261126_135049.csv
  - App_Drone_GCS/flight_logs/flight_stab_20261201_145837.csv
  - App_Drone_GCS/flight_logs/flight_poshold_20261126_134341.csv (STABILIZE segment)
  - App_Drone_GCS/flight_logs/flight_poshold_20261102_172315.csv (STABILIZE segment)
  - App_Drone_GCS/flight_logs/flight_althold_20261126_135146.csv (ALT_HOLD steady reference)
  - App_Drone_GCS/flight_logs/flight_poshold_20261126_135404.csv (POS_HOLD steady reference)
  - App_Drone_GCS/flight_logs/flight_auto_20261126_142235.csv (AUTO_MISSION reference)
Outputs:
  - analysis/results/m1_attitude_summary.csv
  - analysis/figures/fig_4_1_m1_stabilize_response.png
  - analysis/figures/fig_4_2_m1_attitude_std_comparison.png
"""
import os
import sys
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from plot_style import (
    LOGS_DIR, RESULTS_DIR, FIGURES_DIR, apply_academic_style,
    C_BLUE, C_ORANGE, C_GREEN, C_RED, C_GRAY
)

apply_academic_style()

# RC mapping verified from src/drivers/RC_Receiver.cpp lines 168-169:
# target_angle_deg = (rc_us - 1500.0) * (45.0 / 500.0)
RC_TO_DEG = 45.0 / 500.0

FLIGHTS = [
    ("flight_stab_20261126_134739.csv",    0, "STABILIZE (26/11 #1)"),
    ("flight_stab_20261126_135049.csv",    0, "STABILIZE (26/11 #2)"),
    ("flight_stab_20261201_145837.csv",    0, "STABILIZE cơ động (01/12)"),
    ("flight_poshold_20261126_134341.csv", 0, "STABILIZE (26/11 #3)"),
    ("flight_poshold_20261102_172315.csv", 0, "STABILIZE (02/11)"),
    ("flight_althold_20261126_135146.csv", 1, "ALT_HOLD (26/11)"),
    ("flight_poshold_20261126_135404.csv", 2, "POS_HOLD (26/11)"),
    ("flight_auto_20261126_142235.csv",    3, "AUTO_MISSION (26/11)"),
]

def unwrap_yaw_deg(yaw_arr):
    y0 = yaw_arr[0]
    return ((yaw_arr - y0 + 180.0) % 360.0) - 180.0

def run_m1():
    rows = []
    dfs_plot = {}
    for fn, mode_id, label in FLIGHTS:
        fp = os.path.join(LOGS_DIR, fn)
        df = pd.read_csv(fp)
        sub_mode = df[df["flight_mode"] == mode_id].copy()
        n_total_mode = len(sub_mode)
        # Filter airborne samples: alt_m >= 0.30 m (exclude ground spool-up / landing tail)
        air = sub_mode[sub_mode["alt_m"] >= 0.30].copy()
        n_excl = n_total_mode - len(air)
        dur = air["time_s"].iloc[-1] - air["time_s"].iloc[0] if len(air) >= 2 else 0.0

        # Compute stick-commanded target angles in STABILIZE
        air["cmd_roll_deg"]  = (air["rc_roll_us"]  - 1500.0) * RC_TO_DEG
        air["cmd_pitch_deg"] = (air["rc_pitch_us"] - 1500.0) * RC_TO_DEG

        # Hands-off balance subset (stick within ±30 us of 1500 us -> ±2.7 deg)
        ho = air[(air["rc_roll_us"].between(1470, 1530)) & (air["rc_pitch_us"].between(1470, 1530))]

        roll_mean = air["roll_deg"].mean()
        roll_std  = air["roll_deg"].std(ddof=1)
        pitch_mean = air["pitch_deg"].mean()
        pitch_std  = air["pitch_deg"].std(ddof=1)
        tilt_max = np.sqrt(air["roll_deg"]**2 + air["pitch_deg"]**2).max()
        yaw_std  = np.std(unwrap_yaw_deg(air["yaw_deg"].values), ddof=1)

        ho_roll_std  = ho["roll_deg"].std(ddof=1) if len(ho) >= 10 else np.nan
        ho_pitch_std = ho["pitch_deg"].std(ddof=1) if len(ho) >= 10 else np.nan

        # Tracking RMSE against RC stick command (only meaningful in STABILIZE)
        if mode_id == 0:
            # Check sign alignment between cmd_roll/pitch and roll/pitch
            e_r_pos = air["cmd_roll_deg"] - air["roll_deg"]
            e_r_neg = (-air["cmd_roll_deg"]) - air["roll_deg"]
            e_p_pos = air["cmd_pitch_deg"] - air["pitch_deg"]
            e_p_neg = (-air["cmd_pitch_deg"]) - air["pitch_deg"]
            rmse_r = min(np.sqrt(np.mean(e_r_pos**2)), np.sqrt(np.mean(e_r_neg**2)))
            rmse_p = min(np.sqrt(np.mean(e_p_pos**2)), np.sqrt(np.mean(e_p_neg**2)))
            cmd_max_r = np.max(np.abs(air["cmd_roll_deg"]))
            cmd_max_p = np.max(np.abs(air["cmd_pitch_deg"]))
            # Save sign for plotting
            air["cmd_roll_aligned"]  = air["cmd_roll_deg"] if np.sqrt(np.mean(e_r_pos**2)) <= np.sqrt(np.mean(e_r_neg**2)) else -air["cmd_roll_deg"]
            air["cmd_pitch_aligned"] = air["cmd_pitch_deg"] if np.sqrt(np.mean(e_p_pos**2)) <= np.sqrt(np.mean(e_p_neg**2)) else -air["cmd_pitch_deg"]
        else:
            rmse_r = np.nan
            rmse_p = np.nan
            cmd_max_r = np.nan
            cmd_max_p = np.nan

        # Steady-state mean in last 5 s of airborne segment
        t_end = air["time_s"].iloc[-1]
        last5 = air[air["time_s"] >= t_end - 5.0]
        ss_roll  = last5["roll_deg"].mean()
        ss_pitch = last5["pitch_deg"].mean()

        rows.append({
            "file": fn,
            "label": label,
            "mode_id": mode_id,
            "n_total_mode": n_total_mode,
            "n_airborne": len(air),
            "n_excluded_ground": n_excl,
            "dur_air_s": round(dur, 1),
            "alt_max_m": round(air["alt_m"].max(), 2),
            "roll_mean_deg": round(roll_mean, 2),
            "roll_std_deg": round(roll_std, 2),
            "pitch_mean_deg": round(pitch_mean, 2),
            "pitch_std_deg": round(pitch_std, 2),
            "ho_n": len(ho),
            "ho_roll_std_deg": round(ho_roll_std, 2) if not np.isnan(ho_roll_std) else "",
            "ho_pitch_std_deg": round(ho_pitch_std, 2) if not np.isnan(ho_pitch_std) else "",
            "max_tilt_deg": round(tilt_max, 2),
            "yaw_std_deg": round(yaw_std, 2),
            "cmd_max_roll_deg": round(cmd_max_r, 2) if not np.isnan(cmd_max_r) else "",
            "cmd_max_pitch_deg": round(cmd_max_p, 2) if not np.isnan(cmd_max_p) else "",
            "rmse_roll_vs_cmd_deg": round(rmse_r, 2) if not np.isnan(rmse_r) else "",
            "rmse_pitch_vs_cmd_deg": round(rmse_p, 2) if not np.isnan(rmse_p) else "",
            "ss_5s_roll_deg": round(ss_roll, 2),
            "ss_5s_pitch_deg": round(ss_pitch, 2),
            "pass_std_lt_3deg": "DAT" if (roll_std < 3.0 and pitch_std < 3.0) else "VUOT_NGUONG_CO_DONG",
        })
        dfs_plot[fn] = air

    res_df = pd.DataFrame(rows)
    out_csv = os.path.join(RESULTS_DIR, "m1_attitude_summary.csv")
    res_df.to_csv(out_csv, index=False, encoding="utf-8-sig")
    print("=== M1 ATTITUDE SUMMARY ===")
    print(res_df[["label", "n_airborne", "n_excluded_ground", "dur_air_s", "roll_std_deg", "pitch_std_deg", "ho_roll_std_deg", "ho_pitch_std_deg", "max_tilt_deg", "pass_std_lt_3deg"]].to_string(index=False))

    # --- FIGURE 4.1: Steady STABILIZE (26/11 #2) vs Agile STABILIZE (01/12) ---
    fig, axes = plt.subplots(2, 2, figsize=(11.5, 6.8), sharex=False)

    df_steady = dfs_plot["flight_stab_20261126_135049.csv"]
    t_s = df_steady["time_s"] - df_steady["time_s"].iloc[0]
    df_agile = dfs_plot["flight_stab_20261201_145837.csv"]
    t_a = df_agile["time_s"] - df_agile["time_s"].iloc[0]

    # Left top: Steady Roll & Pitch
    ax = axes[0, 0]
    ax.plot(t_s, df_steady["roll_deg"], color=C_BLUE, lw=1.4, label=f"Roll đo (σ = {df_steady['roll_deg'].std():.2f}°)")
    ax.plot(t_s, df_steady["pitch_deg"], color=C_ORANGE, lw=1.4, label=f"Pitch đo (σ = {df_steady['pitch_deg'].std():.2f}°)")
    ax.axhline(0, color=C_GRAY, lw=0.8, ls=":")
    ax.set_title("(a) Bay cân bằng STABILIZE (26/11/2026 — 29,8 s)")
    ax.set_ylabel("Góc tư thế (°)")
    ax.set_xlabel("Thời gian (s)")
    ax.set_ylim(-12, 12)
    ax.legend(loc="upper right")

    # Left bottom: Steady Yaw & Altitude
    ax = axes[1, 0]
    yaw_s = unwrap_yaw_deg(df_steady["yaw_deg"].values)
    ax.plot(t_s, yaw_s, color=C_GREEN, lw=1.4, label=f"Độ lệch Yaw Δψ (σ = {np.std(yaw_s, ddof=1):.2f}°)")
    ax.set_ylabel("Độ lệch hướng mũi Δψ (°)", color=C_GREEN)
    ax.set_xlabel("Thời gian (s)")
    ax.set_title("(b) Hướng mũi và độ cao bay cân bằng (26/11/2026)")
    ax2 = ax.twinx()
    ax2.spines["top"].set_visible(False)
    ax2.plot(t_s, df_steady["alt_m"], color=C_GRAY, lw=1.2, ls="--", label="Độ cao ước lượng (m)")
    ax2.set_ylabel("Độ cao (m)", color=C_GRAY)
    lines1, labels1 = ax.get_legend_handles_labels()
    lines2, labels2 = ax2.get_legend_handles_labels()
    ax.legend(lines1 + lines2, labels1 + labels2, loc="lower right")

    # Right top: Agile Roll vs Command
    ax = axes[0, 1]
    ax.plot(t_a, df_agile["cmd_roll_aligned"], color=C_GRAY, lw=1.2, ls="--", label="Lệnh góc Roll từ RC (°)")
    ax.plot(t_a, df_agile["roll_deg"], color=C_BLUE, lw=1.4, label=f"Roll đo (σ = {df_agile['roll_deg'].std():.2f}°)")
    ax.set_title("(c) Đáp ứng trục Roll khi cơ động mạnh (01/12/2026)")
    ax.set_ylabel("Góc Roll (°)")
    ax.set_xlabel("Thời gian (s)")
    ax.legend(loc="upper right")

    # Right bottom: Agile Pitch vs Command
    ax = axes[1, 1]
    ax.plot(t_a, df_agile["cmd_pitch_aligned"], color=C_GRAY, lw=1.2, ls="--", label="Lệnh góc Pitch từ RC (°)")
    ax.plot(t_a, df_agile["pitch_deg"], color=C_ORANGE, lw=1.4, label=f"Pitch đo (σ = {df_agile['pitch_deg'].std():.2f}°)")
    ax.set_title("(d) Đáp ứng trục Pitch khi cơ động mạnh (01/12/2026)")
    ax.set_ylabel("Góc Pitch (°)")
    ax.set_xlabel("Thời gian (s)")
    ax.legend(loc="upper right")

    fig.tight_layout()
    fig1_path = os.path.join(FIGURES_DIR, "fig_4_1_m1_stabilize_response.png")
    fig.savefig(fig1_path)
    plt.close(fig)

    # --- FIGURE 4.2: Attitude Std comparison across n=8 flights vs 3.0 deg threshold ---
    fig, ax = plt.subplots(figsize=(10.5, 4.8))
    x = np.arange(len(res_df))
    w = 0.36
    b1 = ax.bar(x - w/2, res_df["roll_std_deg"], w, color=C_BLUE, label="Độ lệch chuẩn σ_Roll (°)")
    b2 = ax.bar(x + w/2, res_df["pitch_std_deg"], w, color=C_ORANGE, label="Độ lệch chuẩn σ_Pitch (°)")
    ax.axhline(3.0, color=C_RED, lw=1.8, ls="--", label="Ngưỡng chỉ tiêu M1 khi bay cân bằng (3,0°)")

    for bar in list(b1) + list(b2):
        h = bar.get_height()
        ax.text(bar.get_x() + bar.get_width()/2, h + 0.08, f"{h:.2f}", ha="center", va="bottom", fontsize=8.2)

    ax.set_xticks(x)
    ax.set_xticklabels(res_df["label"], rotation=20, ha="right")
    ax.set_ylabel("Độ lệch chuẩn dao động góc σ (°)")
    ax.set_title("So sánh độ lệch chuẩn dao động tư thế (Roll, Pitch) qua n = 8 phiên bay thực địa")
    ax.set_ylim(0, max(res_df["roll_std_deg"].max(), res_df["pitch_std_deg"].max()) + 0.9)
    ax.legend(loc="upper right")
    fig.tight_layout()
    fig2_path = os.path.join(FIGURES_DIR, "fig_4_2_m1_attitude_std_comparison.png")
    fig.savefig(fig2_path)
    plt.close(fig)
    print(f"Saved M1 outputs: {out_csv}, {fig1_path}, {fig2_path}")

if __name__ == "__main__":
    run_m1()
