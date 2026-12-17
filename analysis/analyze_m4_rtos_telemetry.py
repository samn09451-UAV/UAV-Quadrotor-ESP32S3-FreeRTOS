"""
M4 Real-Time Performance, Memory Footprint & GCS Telemetry Interval Analysis
Inputs:
  - Build output from .vscode/build.ps1 (arduino-cli esp32:esp32:esp32s3:CDCOnBoot=cdc):
      Flash: 1,048,723 / 1,310,720 B (80.0%)
      SRAM static: 48,696 / 327,680 B (14.9%), free: 278,984 B
      FreeRTOS 7 task stacks (FC_esp32_s3.ino): 8192 + 6 * 4096 = 32,768 B
  - Representative flight logs for telemetry interval & gap analysis:
      flight_auto_20261126_142235.csv
      flight_poshold_20261126_135404.csv
      flight_althold_20261126_135146.csv
      flight_althold_20261201_150033.csv
      flight_poshold_20261030_152746.csv
Outputs:
  - analysis/results/m4_rtos_memory_and_telemetry.csv
  - analysis/figures/fig_4_7_m4_memory_and_telemetry_dt.png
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

# Verified exact compile output (2026-12-01, arduino-cli esp32:esp32:esp32s3:CDCOnBoot=cdc)
FLASH_USED  = 1048723
FLASH_MAX   = 1310720
SRAM_STATIC = 48696
SRAM_MAX    = 327680
STACK_7TASK = 8192 + 6 * 4096  # 32,768 B from FC_esp32_s3.ino
SRAM_FREE_AFTER_STACK = SRAM_MAX - SRAM_STATIC - STACK_7TASK

FLIGHTS = [
    ("flight_auto_20261126_142235.csv",    "AUTO_MISSION (26/11)"),
    ("flight_poshold_20261126_135404.csv", "POS_HOLD (26/11)"),
    ("flight_althold_20261126_135146.csv", "ALT_HOLD (26/11)"),
    ("flight_althold_20261201_150033.csv", "ALT_HOLD (01/12)"),
    ("flight_poshold_20261030_152746.csv", "POS_HOLD (30/10)"),
]

def run_m4():
    rows = []
    all_dts_nov26 = []
    for fn, label in FLIGHTS:
        fp = os.path.join(LOGS_DIR, fn)
        df = pd.read_csv(fp)
        # Inter-sample interval Δt_GCS (ms) from wall-clock elapsed time_s in CSV
        dt_ms = np.diff(df["time_s"].values.astype(float)) * 1000.0
        valid_dt = dt_ms[(dt_ms > 0) & (dt_ms < 10000)]
        n_anom = len(dt_ms) - len(valid_dt)
        wall_dur = float(df["time_s"].iloc[-1] - df["time_s"].iloc[0])
        eff_hz = (len(df) - 1) / wall_dur if wall_dur > 0 else 0.0
        gaps_gt_250ms = int(np.sum(valid_dt > 250.0))
        gaps_gt_500ms = int(np.sum(valid_dt > 500.0))

        if "20261126" in fn:
            all_dts_nov26.extend(valid_dt.tolist())

        rows.append({
            "file": fn,
            "label": label,
            "n_samples": len(df),
            "dur_s": round(wall_dur, 1),
            "eff_log_hz": round(eff_hz, 1),
            "dt_mean_ms": round(float(np.mean(valid_dt)), 1),
            "dt_median_ms": round(float(np.median(valid_dt)), 1),
            "dt_std_ms": round(float(np.std(valid_dt, ddof=1)), 1),
            "dt_p95_ms": round(float(np.percentile(valid_dt, 95)), 1),
            "dt_max_ms": round(float(np.max(valid_dt)), 1),
            "gaps_gt_250ms": gaps_gt_250ms,
            "gaps_gt_500ms": gaps_gt_500ms,
            "n_anom_dt": n_anom,
        })

    res_df = pd.DataFrame(rows)
    out_csv = os.path.join(RESULTS_DIR, "m4_rtos_memory_and_telemetry.csv")
    res_df.to_csv(out_csv, index=False, encoding="utf-8-sig")

    mem_df = pd.DataFrame([
        {"resource": "Flash (Program Storage)", "used_bytes": FLASH_USED, "max_bytes": FLASH_MAX,
         "used_pct": round(100.0 * FLASH_USED / FLASH_MAX, 1), "free_bytes": FLASH_MAX - FLASH_USED},
        {"resource": "SRAM Static (Global Vars)", "used_bytes": SRAM_STATIC, "max_bytes": SRAM_MAX,
         "used_pct": round(100.0 * SRAM_STATIC / SRAM_MAX, 1), "free_bytes": SRAM_MAX - SRAM_STATIC},
        {"resource": "SRAM Static + 7 Task Stacks", "used_bytes": SRAM_STATIC + STACK_7TASK, "max_bytes": SRAM_MAX,
         "used_pct": round(100.0 * (SRAM_STATIC + STACK_7TASK) / SRAM_MAX, 1), "free_bytes": SRAM_FREE_AFTER_STACK},
    ])
    mem_csv = os.path.join(RESULTS_DIR, "m4_memory_footprint.csv")
    mem_df.to_csv(mem_csv, index=False, encoding="utf-8-sig")

    print("=== M4 MEMORY FOOTPRINT ===")
    print(mem_df.to_string(index=False))
    print("\n=== M4 GCS TELEMETRY LOGGING INTERVALS ===")
    print(res_df.to_string(index=False))

    # --- FIGURE 4.7: Panel A Memory Footprint | Panel B Telemetry Δt Histogram (26/11 flights) ---
    fig, axes = plt.subplots(1, 2, figsize=(11.8, 4.6))

    # Panel A: Stacked Horizontal Bar of Flash and SRAM
    ax = axes[0]
    cats = ["Bộ nhớ Flash\n(1.280 KB)", "Bộ nhớ SRAM\n(320 KB)"]
    used_main = [FLASH_USED / 1024.0, SRAM_STATIC / 1024.0]
    used_stack = [0.0, STACK_7TASK / 1024.0]
    free_kb = [(FLASH_MAX - FLASH_USED) / 1024.0, SRAM_FREE_AFTER_STACK / 1024.0]
    pct_main = [100 * FLASH_USED / FLASH_MAX, 100 * SRAM_STATIC / SRAM_MAX]
    pct_stack = [0.0, 100 * STACK_7TASK / SRAM_MAX]
    pct_free = [100 - pct_main[0], 100 - pct_main[1] - pct_stack[1]]

    y = np.arange(2)
    ax.barh(y, pct_main, color=C_BLUE, height=0.45, label="Mã chương trình / Biến toàn cục")
    ax.barh(y, pct_stack, left=pct_main, color=C_ORANGE, height=0.45, label="Ngăn xếp 7 tác vụ FreeRTOS (32 KB)")
    ax.barh(y, pct_free, left=[m + s for m, s in zip(pct_main, pct_stack)], color="#CFD8DC", height=0.45, label="Dung lượng trống dự phòng")

    ax.text(pct_main[0] / 2, 0, f"{FLASH_USED/1024:.0f} KB\n({pct_main[0]:.1f}%)", ha="center", va="center", color="white", fontweight="bold", fontsize=9.2)
    ax.text(pct_main[0] + pct_free[0] / 2, 0, f"{(FLASH_MAX-FLASH_USED)/1024:.0f} KB\n({pct_free[0]:.1f}%)", ha="center", va="center", color="#263238", fontsize=8.8)
    ax.text(pct_main[1] / 2, 1, f"{pct_main[1]:.1f}%", ha="center", va="center", color="white", fontweight="bold", fontsize=8.5)
    ax.text(pct_main[1] + pct_stack[1] / 2, 1, f"10%", ha="center", va="center", color="white", fontweight="bold", fontsize=8.2)
    ax.text(pct_main[1] + pct_stack[1] + pct_free[1] / 2, 1, f"Còn trống {SRAM_FREE_AFTER_STACK/1024:.0f} KB ({pct_free[1]:.1f}%)", ha="center", va="center", color="#263238", fontsize=8.8)

    ax.set_yticks(y)
    ax.set_yticklabels(cats)
    ax.invert_yaxis()
    ax.set_xlim(0, 100)
    ax.set_xlabel("Tỷ lệ chiếm dụng bộ nhớ (%)")
    ax.set_title("(a) Tài nguyên Flash & SRAM sau biên dịch ESP32-S3")
    ax.legend(loc="center right", fontsize=8.3)

    # Panel B: Histogram of GCS telemetry dt_ms across 3 flights on 26/11 (n > 6000 intervals)
    ax = axes[1]
    arr = np.array(all_dts_nov26)
    clipped = arr[arr <= 250.0]
    n_over = int(np.sum(arr > 250.0))
    ax.hist(clipped, bins=35, color=C_BLUE, edgecolor="white", alpha=0.88)
    ax.axvline(np.median(arr), color=C_ORANGE, lw=1.6, ls="--", label=f"Trung vị = {np.median(arr):.0f} ms")
    ax.axvline(np.percentile(arr, 95), color=C_RED, lw=1.4, ls=":", label=f"Phân vị 95 = {np.percentile(arr, 95):.0f} ms")
    ax.set_xlabel("Khoảng cách dấu thời gian giữa 2 mẫu CSV liên tiếp Δt_GCS (ms)")
    ax.set_ylabel("Số lượng mẫu")
    ax.set_title(f"(b) Phân bố chu kỳ ghi telemetry trên GCS (n = {len(arr):,}, >250 ms: {n_over})")
    ax.legend(loc="upper right", fontsize=8.5)

    fig.tight_layout()
    fig7_path = os.path.join(FIGURES_DIR, "fig_4_7_m4_memory_and_telemetry_dt.png")
    fig.savefig(fig7_path)
    plt.close(fig)
    print(f"Saved M4 outputs: {out_csv}, {mem_csv}, {fig7_path}")

if __name__ == "__main__":
    run_m4()
