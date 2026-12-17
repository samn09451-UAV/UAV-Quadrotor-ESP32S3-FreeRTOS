"""
M5 Autonomous Mission Verification (C++ Unit Tests + Outdoor Closed-Loop Waypoint Flights)
Inputs:
  - Simulation_AutoMission_GUI/test_mission_core.exe (verified 15/15 PASS)
  - App_Drone_GCS/2.json (7-point planned mission: TAKEOFF -> 5 WPs -> RTL, alt=3.0m, R=2.0m)
  - Outdoor AUTO_MISSION CSV logs (complete + unfavorable/aborted cases):
      flight_auto_20261126_142235.csv   (157.9 s, 182.1 m, alt_max=5.95 m, landing=0.56 m)
      flight_poshold_20261120_160103.csv (108.1 s, matched 2.json area, landing=0.59 m)
      flight_log_20261120_155011.csv    (69.9 s, matched 2.json area, landing=0.56 m)
      flight_log_20261120_170703.csv    (147.3 s, flown 2 min after 2.json saved, landing=3.82 m)
      flight_log_20261120_155802.csv    (79.1 s, landing=5.53 m)
      flight_log_20261120_151143.csv    (70.5 s, landing=5.93 m)
      flight_auto_20261126_141603.csv   (51.8 s in AUTO, pilot took over at 23.04 m from Home)
      flight_auto_20261126_142008.csv   (1.1 s ground abort)
      flight_auto_20261126_142012.csv   (2.4 s ground abort)
Outputs:
  - analysis/results/m5_automission_flights.csv
  - analysis/results/m5_waypoint_errors_2json.csv
  - analysis/figures/fig_4_8_m5_auto_20261126_142235.png
  - analysis/figures/fig_4_9_m5_auto_2json_waypoints.png
  - analysis/figures/fig_4_10_m5_auto_abort_and_summary.png
"""
import os
import sys
import json
import math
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

METERS_PER_DEG_LAT = 111320.0

def latlon_to_ne(lat, lon, ref_lat, ref_lon):
    dn = (lat - ref_lat) * METERS_PER_DEG_LAT
    de = (lon - ref_lon) * METERS_PER_DEG_LAT * math.cos(math.radians(ref_lat))
    return dn, de

AUTO_FLIGHTS = [
    ("flight_auto_20261126_142235.csv",    "26/11 Chuyến chính #1",      "Hoàn thành đầy đủ"),
    ("flight_poshold_20261120_160103.csv", "20/11 Chuyến #2",            "Hoàn thành đầy đủ"),
    ("flight_log_20261120_155011.csv",     "20/11 Chuyến #3",            "Hoàn thành đầy đủ"),
    ("flight_log_20261120_170703.csv",     "20/11 Chuyến #4 (khớp 2.json)", "Hạ lệch gốc (3,82 m)"),
    ("flight_log_20261120_155802.csv",     "20/11 Chuyến #5",            "Hạ lệch gốc (5,53 m)"),
    ("flight_log_20261120_151143.csv",     "20/11 Chuyến #6",            "Hạ lệch gốc (5,93 m)"),
    ("flight_auto_20261126_141603.csv",    "26/11 Chuyến dừng sớm #7",   "Phi công tiếp quản trên không"),
    ("flight_auto_20261126_142008.csv",    "26/11 Thử mặt đất #8",       "Hủy dưới đất (1,1 s)"),
    ("flight_auto_20261126_142012.csv",    "26/11 Thử mặt đất #9",       "Hủy dưới đất (2,4 s)"),
]

def run_m5():
    rows = []
    dfs_cache = {}
    for fn, label, outcome in AUTO_FLIGHTS:
        fp = os.path.join(LOGS_DIR, fn)
        df = pd.read_csv(fp)
        dfs_cache[fn] = df
        am = df[df["flight_mode"] == 3].copy()
        dur_total = float(df["time_s"].iloc[-1] - df["time_s"].iloc[0])
        dur_auto  = float(am["time_s"].iloc[-1] - am["time_s"].iloc[0]) if len(am) >= 2 else 0.0

        # Compute path length in AUTO_MISSION
        pn = am["pos_north_m"].values
        pe = am["pos_east_m"].values
        path_len = float(np.sum(np.sqrt(np.diff(pn)**2 + np.diff(pe)**2))) if len(am) >= 2 else 0.0

        # Cruise altitude RMSE (between first and last point reaching 85% of median cruise target)
        tgt_med = am["target_alt_m"].median() if len(am) else 0.0
        reached = am[am["alt_m"] >= 0.85 * tgt_med] if tgt_med >= 0.5 else pd.DataFrame()
        if len(reached) >= 10:
            cr = am[(am["time_s"] >= reached["time_s"].iloc[0]) & (am["time_s"] <= reached["time_s"].iloc[-1]) & (am["target_alt_m"] >= 0.50)]
        else:
            cr = am[(am["alt_m"] >= 0.40) & (am["target_alt_m"] >= 0.50)]
        alt_rmse = float(np.sqrt(np.mean((cr["target_alt_m"] - cr["alt_m"])**2))) if len(cr) >= 5 else np.nan
        alt_max  = float(am["alt_m"].max()) if len(am) else 0.0
        alt_end  = float(am["alt_m"].iloc[-1]) if len(am) else 0.0
        d_max    = float(am["dist_home_m"].max()) if len(am) else 0.0
        d_end    = float(am["dist_home_m"].iloc[-1]) if len(am) else 0.0
        v_max    = float(am["speed_2d_mps"].max()) if len(am) else 0.0
        sats_avg = float(am["gps_sats"].mean()) if len(am) else 0.0
        hdop_avg = float(am["gps_hdop"].mean()) if len(am) else 0.0
        hacc_avg = float(am["gps_hacc_m"].mean()) if len(am) else 0.0

        # Pass landing <= 1.0 m (only meaningful for airborne flights that landed in AUTO)
        if alt_max < 0.5:
            land_pass = "HUY_DUOI_DAT"
        elif alt_end > 0.5:
            land_pass = "DUNG_SOM_TREN_KHONG"
        else:
            land_pass = "DAT" if d_end <= 1.0 else "KHONG_DAT"

        rows.append({
            "file": fn,
            "label": label,
            "outcome": outcome,
            "n_auto": len(am),
            "dur_total_s": round(dur_total, 1),
            "dur_auto_s": round(dur_auto, 1),
            "path_len_m": round(path_len, 1),
            "dist_home_max_m": round(d_max, 2),
            "alt_max_m": round(alt_max, 2),
            "alt_end_m": round(alt_end, 2),
            "alt_cruise_rmse_m": round(alt_rmse, 3) if not np.isnan(alt_rmse) else "",
            "speed_max_mps": round(v_max, 2),
            "land_dist_home_m": round(d_end, 2),
            "sats_mean": round(sats_avg, 1),
            "hdop_mean": round(hdop_avg, 2),
            "hacc_mean_m": round(hacc_avg, 2),
            "land_le_1m": land_pass,
        })

    res_df = pd.DataFrame(rows)
    out_csv = os.path.join(RESULTS_DIR, "m5_automission_flights.csv")
    res_df.to_csv(out_csv, index=False, encoding="utf-8-sig")
    print("=== M5 AUTO_MISSION FLIGHTS SUMMARY ===")
    print(res_df[["label", "dur_auto_s", "path_len_m", "alt_max_m", "alt_cruise_rmse_m", "land_dist_home_m", "land_le_1m"]].to_string(index=False))

    # --- EXACT WAYPOINT ERROR ANALYSIS vs App_Drone_GCS/2.json ---
    with open(os.path.join(ROOT_DIR, "App_Drone_GCS", "2.json"), "r", encoding="utf-8") as f:
        m2 = json.load(f)
    ref_lat = m2["home"]["lat"]
    ref_lon = m2["home"]["lon"]
    wps = []
    for it in m2["items"]:
        wn, we = latlon_to_ne(it["lat"], it["lon"], ref_lat, ref_lon)
        wps.append({
            "seq": it["seq"], "cmd": it["command"],
            "lat": it["lat"], "lon": it["lon"],
            "N_m": wn, "E_m": we, "alt_m": it["alt"], "radius_m": it["radius"]
        })

    wp_eval_files = [
        "flight_log_20261120_170703.csv",
        "flight_poshold_20261120_160103.csv",
        "flight_log_20261120_155011.csv",
    ]
    wp_rows = []
    for fn in wp_eval_files:
        df = dfs_cache[fn]
        am = df[df["flight_mode"] == 3].copy()
        # Use kalman_lat/lon projected onto 2.json Home frame
        lat_col = np.where(am["kalman_lat"].values != 0, am["kalman_lat"].values, am["lat"].values)
        lon_col = np.where(am["kalman_lon"].values != 0, am["kalman_lon"].values, am["lon"].values)
        fn_N = (lat_col - ref_lat) * METERS_PER_DEG_LAT
        fn_E = (lon_col - ref_lon) * METERS_PER_DEG_LAT * math.cos(math.radians(ref_lat))
        t_arr = am["time_s"].values - am["time_s"].values[0]
        v_arr = am["speed_2d_mps"].values
        alt_arr = am["alt_m"].values

        for wp in wps:
            dists = np.sqrt((fn_N - wp["N_m"])**2 + (fn_E - wp["E_m"])**2)
            # For TAKEOFF, look in first 25 s; for RTL, look in last 35 s; for WPs, find minimum approach
            if wp["cmd"] == "TAKEOFF":
                mask = t_arr <= 25.0
            elif wp["cmd"] == "RTL":
                mask = t_arr >= max(0.0, t_arr[-1] - 35.0)
            else:
                mask = (t_arr >= 8.0) & (alt_arr >= 1.5)
            idxs = np.where(mask)[0]
            if len(idxs) == 0:
                idxs = np.arange(len(dists))
            best_i = idxs[int(np.argmin(dists[idxs]))]
            d_min = float(dists[best_i])
            wp_rows.append({
                "file": fn,
                "seq": wp["seq"],
                "command": wp["cmd"],
                "wp_N_m": round(wp["N_m"], 2),
                "wp_E_m": round(wp["E_m"], 2),
                "radius_m": wp["radius_m"],
                "min_dist_m": round(d_min, 2),
                "t_at_min_s": round(float(t_arr[best_i]), 1),
                "speed_at_min_mps": round(float(v_arr[best_i]), 2),
                "alt_at_min_m": round(float(alt_arr[best_i]), 2),
                "within_radius": "DAT" if d_min <= wp["radius_m"] else "NGOAI_BAN_KINH",
            })

    wp_df = pd.DataFrame(wp_rows)
    wp_csv = os.path.join(RESULTS_DIR, "m5_waypoint_errors_2json.csv")
    wp_df.to_csv(wp_csv, index=False, encoding="utf-8-sig")
    print("\n=== M5 WAYPOINT APPROACH ERRORS VS 2.JSON ===")
    print(wp_df[wp_df["file"] == "flight_log_20261120_170703.csv"].to_string(index=False))

    # --- FIGURE 4.8: Main Closed-Loop Mission flight_auto_20261126_142235.csv ---
    d_main = dfs_cache["flight_auto_20261126_142235.csv"]
    am_m = d_main[d_main["flight_mode"] == 3].copy()
    tm = am_m["time_s"].values - am_m["time_s"].values[0]

    # Infer rough FSM phase boundaries from telemetry (alt, target_alt, dist_home)
    # Takeoff: start until alt reaches 0.9 * max cruise target (~first peak climb)
    # Landing: from last time target_alt starts descending linearly to 0 until end
    t_takeoff_end = tm[np.argmax(am_m["alt_m"].values >= 2.5)] if np.any(am_m["alt_m"].values >= 2.5) else 10.0
    # Find landing start: last index where alt_m > 2.5 m
    idx_hi = np.where(am_m["alt_m"].values > 2.5)[0]
    t_land_start = tm[idx_hi[-1]] if len(idx_hi) else tm[-1] - 15.0

    fig = plt.figure(figsize=(12.2, 7.2))
    gs = fig.add_gridspec(2, 2, width_ratios=[1.05, 1.2])

    # Left (spanning both rows): 2D North-East closed-loop trajectory
    ax_xy = fig.add_subplot(gs[:, 0])
    sc = ax_xy.scatter(am_m["pos_east_m"], am_m["pos_north_m"], c=tm, cmap="plasma", s=8, zorder=3)
    ax_xy.plot(am_m["pos_east_m"], am_m["pos_north_m"], color=C_GRAY, lw=0.7, alpha=0.5, zorder=2)
    ax_xy.plot(0, 0, "g^", ms=11, mec="black", zorder=6, label="Điểm gốc Home (0, 0)")
    ax_xy.plot(am_m["pos_east_m"].iloc[-1], am_m["pos_north_m"].iloc[-1], "r*", ms=13, mec="black", zorder=6,
               label=f"Điểm hạ cánh (cách Home {am_m['dist_home_m'].iloc[-1]:.2f} m)")
    c_home = Circle((0, 0), 1.0, fill=False, ec=C_RED, lw=1.4, ls="--", label="Ngưỡng hạ cánh M5 (1,0 m)")
    ax_xy.add_patch(c_home)
    cbar = fig.colorbar(sc, ax=ax_xy, fraction=0.046, pad=0.04)
    cbar.set_label("Thời gian bay tự hành (s)")
    ax_xy.set_aspect("equal", "box")
    ax_xy.set_xlabel("Tọa độ Đông East (m)")
    ax_xy.set_ylabel("Tọa độ Bắc North (m)")
    ax_xy.set_title("(a) Quỹ đạo 2D khép kín (26/11 — 182,1 m, 157 s)")
    ax_xy.legend(loc="lower right", fontsize=8.2)

    # Top right: Altitude profile with Alpha Blending band & inferred FSM phases
    ax_z = fig.add_subplot(gs[0, 1])
    ax_z.axvspan(0, t_takeoff_end, color="#E3F2FD", alpha=0.65, label="Cất cánh (Takeoff)")
    ax_z.axvspan(t_land_start, tm[-1], color="#FCE4EC", alpha=0.65, label="Hạ cánh (Landing)")
    ax_z.axhspan(4.5, 6.0, color="#FFF3CD", alpha=0.55, label="Vùng 4,5–6,0 m")
    ax_z.plot(tm, am_m["raw_alt_m"], color=C_GRAY, lw=0.9, alpha=0.7, label="Độ cao thô (m)")
    ax_z.plot(tm, am_m["alt_m"], color=C_BLUE, lw=1.6, label="Ước lượng Kalman Z (m)")
    ax_z.plot(tm, am_m["target_alt_m"], color=C_RED, lw=1.2, ls="--", label="Độ cao đặt (m)")
    ax_z.set_ylabel("Độ cao (m)")
    ax_z.set_xlabel("Thời gian (s)")
    ax_z.set_title(f"(b) Đáp ứng độ cao hành trình (RMSE = {res_df.loc[0,'alt_cruise_rmse_m']:.2f} m, max = 5,95 m)")
    ax_z.legend(loc="upper left", ncol=2, fontsize=7.6)

    # Bottom right: Ground speed & Yaw heading over time
    ax_v = fig.add_subplot(gs[1, 1])
    ax_v.plot(tm, am_m["speed_2d_mps"], color=C_BLUE, lw=1.4, label=f"Vận tốc mặt đất v_gnd (max = {am_m['speed_2d_mps'].max():.2f} m/s)")
    ax_v.axhline(0.40, color=C_GREEN, lw=1.1, ls="--", label="Ngưỡng tốc độ đạt điểm (0,40 m/s)")
    ax_v.set_ylabel("Vận tốc ngang (m/s)", color=C_BLUE)
    ax_v.set_xlabel("Thời gian (s)")
    ax_v.set_title("(c) Vận tốc hành trình và góc hướng mũi Yaw (ESEKF)")
    ax_y = ax_v.twinx()
    ax_y.spines["top"].set_visible(False)
    ax_y.plot(tm, am_m["yaw_deg"], color=C_ORANGE, lw=1.0, alpha=0.75, label="Góc hướng mũi Yaw (°)")
    ax_y.set_ylabel("Góc Yaw (°)", color=C_ORANGE)
    l1, lb1 = ax_v.get_legend_handles_labels()
    l2, lb2 = ax_y.get_legend_handles_labels()
    ax_v.legend(l1 + l2, lb1 + lb2, loc="upper right", fontsize=7.8)

    fig.tight_layout()
    fig8_path = os.path.join(FIGURES_DIR, "fig_4_8_m5_auto_20261126_142235.png")
    fig.savefig(fig8_path)
    plt.close(fig)

    # --- FIGURE 4.9: Planned 2.json Waypoints vs Actual Flown Trajectories (20/11) ---
    fig, axes = plt.subplots(1, 2, figsize=(12.2, 5.2), gridspec_kw={"width_ratios": [1.15, 1.05]})
    ax = axes[0]
    wp_N = [w["N_m"] for w in wps]
    wp_E = [w["E_m"] for w in wps]
    ax.plot(wp_E, wp_N, "k--o", lw=1.4, ms=7, mfc="yellow", mec="black", zorder=5, label="Lộ trình đặt (App_Drone_GCS/2.json)")
    for w in wps:
        if w["cmd"] == "WAYPOINT":
            c = Circle((w["E_m"], w["N_m"]), w["radius_m"], fill=False, ec=C_GRAY, lw=0.9, ls=":")
            ax.add_patch(c)
            ax.annotate(f"WP{w['seq']}", (w["E_m"], w["N_m"]), xytext=(5, 5), textcoords="offset points", fontsize=8.5, fontweight="bold")
    ax.annotate("HOME/RTL", (0, 0), xytext=(6, 6), textcoords="offset points", fontsize=8.5, fontweight="bold", color=C_GREEN)

    traj_styles = [
        ("flight_log_20261120_170703.csv",    C_BLUE,   "Chuyến 17:07 (khớp 2.json, đáp 3,82 m)"),
        ("flight_poshold_20261120_160103.csv", C_GREEN,  "Chuyến 16:01 (đáp cách Home 0,59 m)"),
        ("flight_log_20261120_155011.csv",    C_ORANGE, "Chuyến 15:50 (đáp cách Home 0,56 m)"),
    ]
    for fn, col, lbl in traj_styles:
        am = dfs_cache[fn]
        am = am[am["flight_mode"] == 3]
        lat_c = np.where(am["kalman_lat"].values != 0, am["kalman_lat"].values, am["lat"].values)
        lon_c = np.where(am["kalman_lon"].values != 0, am["kalman_lon"].values, am["lon"].values)
        fn_N = (lat_c - ref_lat) * METERS_PER_DEG_LAT
        fn_E = (lon_c - ref_lon) * METERS_PER_DEG_LAT * math.cos(math.radians(ref_lat))
        ax.plot(fn_E, fn_N, color=col, lw=1.5, alpha=0.88, label=lbl)

    ax.set_aspect("equal", "box")
    ax.set_ylim(-15.5, 3.2)
    ax.set_xlabel("Tọa độ Đông East tương đối theo Home 2.json (m)")
    ax.set_ylabel("Tọa độ Bắc North tương đối theo Home 2.json (m)")
    ax.set_title("(a) So sánh lộ trình đặt 2.json và quỹ đạo bay thực tế (20/11)")
    ax.legend(loc="lower left", fontsize=7.8)

    # Right: Bar chart of minimum approach distance to WP2..WP6 + RTL for flight_log_20261120_170703
    ax = axes[1]
    sub_wp = wp_df[wp_df["file"] == "flight_log_20261120_170703.csv"]
    x = np.arange(len(sub_wp))
    cols = [C_BLUE if r == "DAT" else C_RED for r in sub_wp["within_radius"]]
    bars = ax.bar(x, sub_wp["min_dist_m"], color=cols, width=0.55)
    ax.axhline(2.0, color=C_RED, lw=1.5, ls="--", label="Bán kính đạt điểm đặt R = 2,0 m")
    for b in bars:
        h = b.get_height()
        ax.text(b.get_x() + b.get_width()/2, h + 0.08, f"{h:.2f} m", ha="center", va="bottom", fontsize=8.5)
    ax.set_xticks(x)
    ax.set_xticklabels([f"{r['command']}\n(#{r['seq']})" for _, r in sub_wp.iterrows()], fontsize=8.5)
    ax.set_ylabel("Khoảng cách tiếp cận nhỏ nhất tới điểm đặt (m)")
    ax.set_title("(b) Sai số tiếp cận từng điểm trên chuyến 20/11 (17:07)")
    ax.set_ylim(0, max(sub_wp["min_dist_m"].max() + 0.6, 2.5))
    ax.legend(loc="upper right", fontsize=8.5)

    fig.tight_layout()
    fig9_path = os.path.join(FIGURES_DIR, "fig_4_9_m5_auto_2json_waypoints.png")
    fig.savefig(fig9_path)
    plt.close(fig)

    # --- FIGURE 4.10: Unfavorable case (26/11 14:16 pilot abort) + Landing error across n=7 airborne AUTO flights ---
    fig, axes = plt.subplots(1, 2, figsize=(12.2, 4.7), gridspec_kw={"width_ratios": [1.0, 1.2]})

    # Left: Unfavorable flight_auto_20261126_141603.csv
    d_ab = dfs_cache["flight_auto_20261126_141603.csv"]
    ta = d_ab["time_s"] - d_ab["time_s"].iloc[0]
    ax = axes[0]
    m3 = d_ab["flight_mode"] == 3
    m1 = d_ab["flight_mode"] == 1
    ax.plot(ta[m3], d_ab["dist_home_m"][m3], color=C_BLUE, lw=1.6, label="Khoảng cách Home — AUTO_MISSION (m)")
    ax.plot(ta[m1], d_ab["dist_home_m"][m1], color=C_RED, lw=1.6, label="Khoảng cách Home — Phi công chuyển ALT_HOLD")
    ax2 = ax.twinx()
    ax2.spines["top"].set_visible(False)
    ax2.plot(ta, d_ab["alt_m"], color=C_GRAY, lw=1.2, ls="--", label="Độ cao ước lượng (m)")
    ax2.set_ylabel("Độ cao (m)", color=C_GRAY)
    ax.set_xlabel("Thời gian (s)")
    ax.set_ylabel("Khoảng cách tới Home (m)", color=C_BLUE)
    ax.set_title("(a) Trường hợp không hoàn tất: dừng sớm tại 23,04 m (26/11)")
    l1, lb1 = ax.get_legend_handles_labels()
    l2, lb2 = ax2.get_legend_handles_labels()
    ax.legend(l1 + l2, lb1 + lb2, loc="upper left", fontsize=7.6)

    # Right: Landing distance from Home across all n = 7 airborne AUTO flights
    ax = axes[1]
    air_res = res_df[res_df["alt_max_m"] >= 0.5].copy()
    y = np.arange(len(air_res))
    cols = [C_GREEN if s == "DAT" else (C_ORANGE if s == "KHONG_DAT" else C_RED) for s in air_res["land_le_1m"]]
    bars = ax.barh(y, air_res["land_dist_home_m"], color=cols, height=0.58)
    ax.axvline(1.0, color=C_RED, lw=1.6, ls="--", label="Ngưỡng hạ cánh về Home M5 (1,0 m)")
    for b, (_, r) in zip(bars, air_res.iterrows()):
        w = b.get_width()
        tag = f"{w:.2f} m" if r["land_le_1m"] != "DUNG_SOM_TREN_KHONG" else f"{w:.2f} m (dừng sớm)"
        ax.text(w + 0.35, b.get_y() + b.get_height()/2, tag, va="center", ha="left", fontsize=8.3)
    ax.set_yticks(y)
    ax.set_yticklabels(air_res["label"], fontsize=8.6)
    ax.invert_yaxis()
    ax.set_xlabel("Khoảng cách kết thúc so với điểm gốc Home (m)")
    ax.set_title("(b) So sánh sai số kết thúc qua n = 7 chuyến AUTO trên không")
    ax.set_xlim(0, air_res["land_dist_home_m"].max() + 7.5)
    ax.legend(loc="lower right", fontsize=8.3)

    fig.tight_layout()
    fig10_path = os.path.join(FIGURES_DIR, "fig_4_10_m5_auto_abort_and_summary.png")
    fig.savefig(fig10_path)
    plt.close(fig)
    print(f"Saved M5 outputs: {out_csv}, {wp_csv}, {fig8_path}, {fig9_path}, {fig10_path}")

if __name__ == "__main__":
    run_m5()
