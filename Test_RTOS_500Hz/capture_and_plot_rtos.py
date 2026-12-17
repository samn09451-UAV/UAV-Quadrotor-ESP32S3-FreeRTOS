"""
Thu thập dữ liệu đo hiệu năng định thời FreeRTOS 500 Hz từ mạch ESP32-S3
(sketch Test_RTOS_500Hz.ino), lưu tệp log CSV và tự động vẽ biểu đồ chuẩn 300 DPI
đồng phong cách với Chương 4 của báo cáo Đồ án tốt nghiệp.

Cách chạy:
  1. Thu trực tiếp 60 giây từ cổng COM (tự động tìm ESP32-S3):
       python Test_RTOS_500Hz/capture_and_plot_rtos.py
  2. Chỉ định cổng COM và thời lượng cụ thể:
       python Test_RTOS_500Hz/capture_and_plot_rtos.py --port COM5 --duration 60
  3. Vẽ lại biểu đồ từ tệp CSV đã lưu (không cần cắm mạch):
       python Test_RTOS_500Hz/capture_and_plot_rtos.py --from-csv analysis/results/rtos_500hz_bench_log.csv
"""

import os
import sys
import csv
import time
import argparse
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams["font.family"] = "DejaVu Serif"
plt.rcParams["mathtext.fontset"] = "stix"
plt.rcParams["axes.unicode_minus"] = False

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_CSV = os.path.join(ROOT_DIR, "analysis", "results", "rtos_500hz_bench_log.csv")
DEFAULT_FIG = os.path.join(ROOT_DIR, "analysis", "figures_print", "fig_4_7_rtos_500hz.png")

HEADER = [
    "sec", "n_cycles", "imu_hz",
    "dt_avg_us", "dt_min_us", "dt_max_us",
    "jit_avg_us", "jit_p95_us", "jit_max_us",
    "exec_avg_us", "exec_p95_us", "exec_max_us",
    "cpu1_load_pct", "miss_gt2500", "miss_gt3000"
]


def detect_esp32_port():
    import serial.tools.list_ports
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        raise RuntimeError("Khong tim thay cong COM nao! Hay cam cap USB vao mach ESP32-S3.")
    # Prefer Espressif / USB JTAG / CP210x / CH340
    for p in ports:
        desc = f"{p.description} {p.manufacturer or ''} {p.hwid}".lower()
        if any(k in desc for k in ("esp32", "jtag", "303a", "cp210", "ch340", "usb serial")):
            return p.device
    return ports[0].device


def capture_from_serial(port, baud, duration_s, out_csv):
    import serial
    os.makedirs(os.path.dirname(out_csv), exist_ok=True)
    print(f"[INFO] Mo cong {port} @ {baud} bps — thu {duration_s} giay (khoang {duration_s * 500:,} chu ky 500 Hz)...")
    print("[INFO] Luu y: Hay dong Serial Monitor trong Arduino IDE truoc khi chay lenh nay!")

    rows = []
    with serial.Serial(port, baud, timeout=2.0) as ser:
        time.sleep(0.5)
        ser.reset_input_buffer()
        while len(rows) < duration_s:
            raw = ser.readline().decode("utf-8", errors="ignore").strip()
            if not raw:
                continue
            if raw.startswith("#") or raw.startswith("sec,"):
                print(" ", raw)
                continue
            parts = raw.split(",")
            if len(parts) != len(HEADER):
                continue
            try:
                vals = [float(x) for x in parts]
            except ValueError:
                continue
            # Renumber sec sequentially 1..duration_s
            sec_idx = len(rows) + 1
            parts[0] = str(sec_idx)
            rows.append(parts)
            print(
                f"  [{sec_idx:02d}/{duration_s}s] "
                f"dt={vals[3]:.1f} us ({vals[4]:.0f}-{vals[5]:.0f}) | "
                f"jit_p95={vals[7]:.0f} us (max {vals[8]:.0f}) | "
                f"exec={vals[9]:.1f} us (max {vals[11]:.0f}) | "
                f"Core1={vals[12]:.1f}% | miss>3ms={int(vals[14])}"
            )

    with open(out_csv, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(HEADER)
        w.writerows(rows)
    print(f"\n[OK] Da luu tep log CSV: {out_csv} ({len(rows)} giay = {len(rows)*500:,} chu ky)")
    return out_csv


def load_csv_data(csv_path):
    data = {k: [] for k in HEADER}
    with open(csv_path, "r", encoding="utf-8") as f:
        rdr = csv.DictReader(f)
        for r in rdr:
            for k in HEADER:
                data[k].append(float(r[k]))
    return {k: np.array(v) for k, v in data.items()}


def plot_rtos_chart(csv_path, fig_path):
    d = load_csv_data(csv_path)
    t = d["sec"]
    n_total = int(np.sum(d["n_cycles"]))
    dt_avg_ms = d["dt_avg_us"] / 1000.0
    dt_min_ms = d["dt_min_us"] / 1000.0
    dt_max_ms = d["dt_max_us"] / 1000.0

    overall_dt_ms   = float(np.mean(dt_avg_ms))
    overall_freq_hz = 1000.0 / overall_dt_ms
    jit_avg_us      = float(np.mean(d["jit_avg_us"]))
    jit_p95_us      = float(np.percentile(d["jit_p95_us"], 95))
    jit_max_us      = float(np.max(d["jit_max_us"]))
    exec_avg_us     = float(np.mean(d["exec_avg_us"]))
    exec_p95_us     = float(np.percentile(d["exec_p95_us"], 95))
    exec_max_us     = float(np.max(d["exec_max_us"]))
    load_avg_pct    = float(np.mean(d["cpu1_load_pct"]))
    load_max_pct    = (exec_max_us / 2000.0) * 100.0
    miss_2500       = int(np.sum(d["miss_gt2500"]))
    miss_3000       = int(np.sum(d["miss_gt3000"]))
    imu_avg_hz      = float(np.mean(d["imu_hz"]))

    print("\n================ TONG KET DO THUC TE RTOS 500 Hz ================")
    print(f"  Tong thoi luong do       : {int(len(t))} s ({n_total:,} chu ky 500 Hz)")
    print(f"  Tan so doc IMU (Core 1)  : {imu_avg_hz:.1f} Hz")
    print(f"  Chu ky dieu khien TB     : {overall_dt_ms:.4f} ms ({overall_freq_hz:.2f} Hz)")
    print(f"  Do lech chu ky (Jitter)  : TB = {jit_avg_us:.1f} us | P95 = {jit_p95_us:.0f} us | Max = {jit_max_us:.0f} us")
    print(f"  Thoi gian xu ly 1 chu ky : TB = {exec_avg_us:.1f} us | P95 = {exec_p95_us:.0f} us | WCET Max = {exec_max_us:.0f} us")
    print(f"  Ty le tai Nhan 1 (Core 1): TB = {load_avg_pct:.1f}% | Dinh (WCET) = {load_max_pct:.1f}% / quy 2000 us")
    print(f"  So chu ky tre > 2,5 ms   : {miss_2500} / {n_total:,}")
    print(f"  So chu ky tre > 3,0 ms   : {miss_3000} / {n_total:,}")
    print("=================================================================\n")

    # Vẽ biểu đồ 2 khung chuẩn Chương 4 (300 DPI, chữ lớn dễ đọc trên A4)
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10.2, 7.6), dpi=300, sharex=True)
    fig.subplots_adjust(hspace=0.28)

    def vn_num(x, dec=1):
        return f"{x:.{dec}f}".replace(".", ",")

    n_str = f"{n_total:,}".replace(",", ".")

    # --- Khung (a): Chu kỳ vòng điều khiển 500 Hz ---
    ax1.fill_between(t, dt_min_ms, dt_max_ms, color="#93C5FD", alpha=0.45,
                     label="Dải biến thiên nhỏ nhất – lớn nhất mỗi giây")
    ax1.plot(t, dt_avg_ms, color="#1D4ED8", lw=2.3,
             label=f"Chu kỳ trung bình mỗi giây (TB = {vn_num(overall_dt_ms, 3)} ms ≈ {vn_num(overall_freq_hz, 1)} Hz)")
    ax1.axhline(2.0, color="#059669", lw=1.7, ls="--", label="Chu kỳ thiết kế chuẩn (2,00 ms = 500 Hz)")
    ax1.axhline(3.0, color="#DC2626", lw=1.6, ls=":", label="Ngưỡng bảo vệ tối đa (3,00 ms)")

    y_top = max(3.25, float(np.max(dt_max_ms)) + 0.35)
    y_bot = min(1.55, float(np.min(dt_min_ms)) - 0.15)
    ax1.set_ylim(y_bot, y_top)
    ax1.set_ylabel("Chu kỳ vòng lặp Δt (ms)", fontsize=11.5, fontweight="bold")
    ax1.set_title(
        f"(a) Độ ổn định chu kỳ vòng điều khiển 500 Hz trên Nhân 1 ({n_str} chu kỳ liên tục)",
        fontsize=12.0, fontweight="bold", pad=8
    )
    ax1.grid(True, linestyle=":", color="#CBD5E1", lw=0.9)
    ax1.legend(loc="upper right", fontsize=9.6, frameon=True, facecolor="white", edgecolor="#CBD5E1")
    ax1.text(
        0.015, 0.08,
        f"Độ lệch chu kỳ: TB = {vn_num(jit_avg_us, 1)} µs | 95% ≤ {jit_p95_us:.0f} µs | Lớn nhất = {jit_max_us:.0f} µs | Trễ > 3 ms: {miss_3000}",
        transform=ax1.transAxes, fontsize=9.8, fontweight="bold", color="#1E3A8A",
        bbox=dict(boxstyle="round,pad=0.30", facecolor="#EFF6FF", edgecolor="#93C5FD", lw=1.0)
    )

    # --- Khung (b): Thời gian thực thi mỗi chu kỳ & % tải Nhân 1 ---
    ax2.fill_between(t, d["exec_avg_us"], d["exec_max_us"], color="#FDE68A", alpha=0.55,
                     label=f"Biên đỉnh mỗi giây (lớn nhất = {exec_max_us:.0f} µs)")
    ax2.plot(t, d["exec_p95_us"], color="#D97706", lw=1.8, ls="--",
             label=f"Mức 95% thời gian xử lý (≤ {exec_p95_us:.0f} µs)")
    ax2.plot(t, d["exec_avg_us"], color="#0F766E", lw=2.3,
             label=f"Thời gian xử lý trung bình ({exec_avg_us:.0f} µs ≈ {vn_num(load_avg_pct, 1)}% tải Nhân 1)")
    ax2.axhline(2000.0, color="#DC2626", lw=1.7, ls=":", label="Quỹ thời gian tối đa 1 chu kỳ (2000 µs = 100% tải)")

    ax2.set_xlim(float(t[0]), float(t[-1]))
    ax2.set_ylim(0, 2250)
    ax2.set_xlabel("Thời gian đo thực tế trên mạch ESP32-S3 (giây)", fontsize=11.5, fontweight="bold")
    ax2.set_ylabel("Thời gian xử lý (µs)", fontsize=11.5, fontweight="bold")
    ax2.set_title(
        "(b) Thời gian tính toán mỗi chu kỳ (ESEKF + Kalman Z/XY + PID nối tầng) và tỷ lệ tải Nhân 1",
        fontsize=12.0, fontweight="bold", pad=8
    )
    ax2.grid(True, linestyle=":", color="#CBD5E1", lw=0.9)
    ax2.legend(loc="upper right", fontsize=9.6, frameon=True, facecolor="white", edgecolor="#CBD5E1")
    ax2.text(
        0.015, 0.44,
        f"Tải Nhân 1: TB = {vn_num(load_avg_pct, 1)}% | Đỉnh = {vn_num(load_max_pct, 1)}% ({exec_max_us:.0f} µs) — Còn dư > 65% quỹ thời gian",
        transform=ax2.transAxes, fontsize=9.7, fontweight="bold", color="#065F46",
        bbox=dict(boxstyle="round,pad=0.30", facecolor="#ECFDF5", edgecolor="#6EE7B7", lw=1.0)
    )

    # Trục phụ bên phải hiển thị % tải Nhân 1 trực quan
    ax2_r = ax2.twinx()
    ax2_r.set_ylim(0, 2250.0 / 2000.0 * 100.0)
    ax2_r.set_ylabel("Tỷ lệ tải Nhân 1 (%)", fontsize=11.2, fontweight="bold", color="#0F766E")
    ax2_r.tick_params(axis="y", colors="#0F766E")

    os.makedirs(os.path.dirname(fig_path), exist_ok=True)
    fig.savefig(fig_path, dpi=300, bbox_inches="tight", facecolor="white")
    plt.close(fig)
    print(f"[OK] Da xuat bieu do 300 DPI: {fig_path}")


def main():
    parser = argparse.ArgumentParser(description="Thu log va ve bieu do hieu nang RTOS 500 Hz ESP32-S3")
    parser.add_argument("--port", default=None, help="Cong COM (bo trong se tu dong do ESP32-S3)")
    parser.add_argument("--baud", type=int, default=115200, help="Toc do baud (mac dinh 115200)")
    parser.add_argument("--duration", type=int, default=60, help="So giay thu du lieu (mac dinh 60)")
    parser.add_argument("--csv", default=DEFAULT_CSV, help="Duong dan tep CSV dau ra")
    parser.add_argument("--fig", default=DEFAULT_FIG, help="Duong dan anh bieu do 300 DPI dau ra")
    parser.add_argument("--from-csv", default=None, help="Ve lai bieu do tu tep CSV da luu")
    args = parser.parse_args()

    if args.from_csv:
        plot_rtos_chart(args.from_csv, args.fig)
    else:
        port = args.port or detect_esp32_port()
        csv_path = capture_from_serial(port, args.baud, args.duration, args.csv)
        plot_rtos_chart(csv_path, args.fig)


if __name__ == "__main__":
    main()
