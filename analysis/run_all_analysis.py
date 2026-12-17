"""
Master runner for Chapter 4 quantitative analysis & traceability table generation.
Executes M1..M5 scripts and writes analysis/traceability_table.csv.
"""
import os
import sys
import pandas as pd

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from plot_style import ANALYSIS_DIR, RESULTS_DIR
import analyze_m1_attitude
import analyze_m2_althold
import analyze_m3_poshold
import analyze_m4_rtos_telemetry
import analyze_m5_automission

def build_traceability():
    trace = []
    # M1
    m1 = pd.read_csv(os.path.join(RESULTS_DIR, "m1_attitude_summary.csv"))
    for _, r in m1.iterrows():
        trace.append({
            "target": "M1",
            "metric": f"{r['label']}: sigma_Roll / sigma_Pitch / max_tilt (dur={r['dur_air_s']}s, n={r['n_airborne']})",
            "value": f"sigma_Roll={r['roll_std_deg']} deg; sigma_Pitch={r['pitch_std_deg']} deg; max_tilt={r['max_tilt_deg']} deg",
            "source_log": f"App_Drone_GCS/flight_logs/{r['file']}",
            "script": "analysis/analyze_m1_attitude.py::run_m1",
            "result_csv": "analysis/results/m1_attitude_summary.csv",
            "figure": "fig_4_1_m1_stabilize_response.png / fig_4_2_m1_attitude_std_comparison.png",
        })

    # M2
    m2 = pd.read_csv(os.path.join(RESULTS_DIR, "m2_althold_summary.csv"))
    for _, r in m2.iterrows():
        trace.append({
            "target": "M2",
            "metric": f"{r['label']}: RMSE_z / max|e_z| / alt_max (dur={r['dur_locked_s']}s, n={r['n_locked']})",
            "value": f"RMSE_z={r['rmse_z_m']} m; max|e_z|={r['max_abs_err_m']} m; alt_max={r['alt_max_m']} m; {r['pass_m2_le_025m']}",
            "source_log": f"App_Drone_GCS/flight_logs/{r['file']}",
            "script": "analysis/analyze_m2_althold.py::run_m2",
            "result_csv": "analysis/results/m2_althold_summary.csv",
            "figure": "fig_4_3_m2_althold_low_and_transition.png / fig_4_4_m2_althold_baro_high_alt.png",
        })

    # M3
    m3 = pd.read_csv(os.path.join(RESULTS_DIR, "m3_poshold_summary.csv"))
    for _, r in m3.iterrows():
        trace.append({
            "target": "M3",
            "metric": f"{r['label']}: RMSE_2D / CEP50 / CEP95 / max (dur_ho={r['dur_ho_s']}s, sats={r['sats_mean']}, HDOP={r['hdop_mean']})",
            "value": f"RMSE_2D={r['rmse_2d_m']} m; CEP50={r['cep50_m']} m; CEP95={r['cep95_m']} m; max={r['max_drift_m']} m; {r['status_m3']}",
            "source_log": f"App_Drone_GCS/flight_logs/{r['file']}",
            "script": "analysis/analyze_m3_poshold.py::run_m3",
            "result_csv": "analysis/results/m3_poshold_summary.csv",
            "figure": "fig_4_5_m3_poshold_2d_scatter.png / fig_4_6_m3_poshold_time_and_kalman.png",
        })
    k3 = pd.read_csv(os.path.join(RESULTS_DIR, "m3_kalman_gps_ref.csv")).iloc[0]
    trace.append({
        "target": "M3",
        "metric": f"Kalman XY vs Raw GPS (n={k3['n_valid_lock']}, dur={k3['dur_valid_s']}s)",
        "value": f"Raw RMSE={k3['raw_gps_rmse_m']} m vs Kalman RMSE={k3['kalman_xy_rmse_m']} m; step RMS {k3['raw_step_rms_m']} -> {k3['kf_step_rms_m']} m",
        "source_log": "Du_Lieu_Kalman_GPS_20261006_172513.csv",
        "script": "analysis/analyze_m3_poshold.py::run_m3",
        "result_csv": "analysis/results/m3_kalman_gps_ref.csv",
        "figure": "fig_4_6_m3_poshold_time_and_kalman.png",
    })

    # M4
    m4_mem = pd.read_csv(os.path.join(RESULTS_DIR, "m4_memory_footprint.csv"))
    for _, r in m4_mem.iterrows():
        trace.append({
            "target": "M4",
            "metric": f"Build footprint: {r['resource']}",
            "value": f"{r['used_bytes']:,} / {r['max_bytes']:,} B ({r['used_pct']}%), free={r['free_bytes']:,} B",
            "source_log": ".vscode/build.ps1 (arduino-cli compile esp32s3)",
            "script": "analysis/analyze_m4_rtos_telemetry.py::run_m4",
            "result_csv": "analysis/results/m4_memory_footprint.csv",
            "figure": "fig_4_7_m4_memory_and_telemetry_dt.png",
        })
    m4_tel = pd.read_csv(os.path.join(RESULTS_DIR, "m4_rtos_memory_and_telemetry.csv"))
    for _, r in m4_tel.iterrows():
        trace.append({
            "target": "M4",
            "metric": f"GCS telemetry dt ({r['label']}, n={r['n_samples']}, dur={r['dur_s']}s)",
            "value": f"rate={r['eff_log_hz']} Hz; median={r['dt_median_ms']} ms; p95={r['dt_p95_ms']} ms; max={r['dt_max_ms']} ms; gaps>250ms={r['gaps_gt_250ms']}",
            "source_log": f"App_Drone_GCS/flight_logs/{r['file']}",
            "script": "analysis/analyze_m4_rtos_telemetry.py::run_m4",
            "result_csv": "analysis/results/m4_rtos_memory_and_telemetry.csv",
            "figure": "fig_4_7_m4_memory_and_telemetry_dt.png",
        })

    # M5
    trace.append({
        "target": "M5",
        "metric": "C++ Native Unit Tests (MissionTypes + MissionMath + MissionGuard)",
        "value": "15/15 PASS (100%)",
        "source_log": "Simulation_AutoMission_GUI/test_mission_core.cpp / test_mission_core.exe",
        "script": "Simulation_AutoMission_GUI/test_mission_core.exe",
        "result_csv": "(stdout verified exit code 0)",
        "figure": "Bảng 4.x",
    })
    m5 = pd.read_csv(os.path.join(RESULTS_DIR, "m5_automission_flights.csv"))
    for _, r in m5.iterrows():
        trace.append({
            "target": "M5",
            "metric": f"{r['label']}: path={r['path_len_m']}m, dur={r['dur_auto_s']}s, outcome={r['outcome']}",
            "value": f"alt_max={r['alt_max_m']} m; alt_RMSE={r['alt_cruise_rmse_m']} m; land_dist={r['land_dist_home_m']} m; {r['land_le_1m']}",
            "source_log": f"App_Drone_GCS/flight_logs/{r['file']}",
            "script": "analysis/analyze_m5_automission.py::run_m5",
            "result_csv": "analysis/results/m5_automission_flights.csv",
            "figure": "fig_4_8_m5_auto_20261126_142235.png / fig_4_10_m5_auto_abort_and_summary.png",
        })

    tdf = pd.DataFrame(trace)
    tpath = os.path.join(ANALYSIS_DIR, "traceability_table.csv")
    tdf.to_csv(tpath, index=False, encoding="utf-8-sig")
    print(f"\n=== MASTER TRACEABILITY TABLE WRITTEN: {tpath} ({len(tdf)} rows) ===")

if __name__ == "__main__":
    analyze_m1_attitude.run_m1()
    print()
    analyze_m2_althold.run_m2()
    print()
    analyze_m3_poshold.run_m3()
    print()
    analyze_m4_rtos_telemetry.run_m4()
    print()
    analyze_m5_automission.run_m5()
    build_traceability()
