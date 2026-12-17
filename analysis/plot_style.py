import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT_DIR = r"d:\FIle_Project\File_DATN\FC_esp32_s3"
LOGS_DIR = os.path.join(ROOT_DIR, "App_Drone_GCS", "flight_logs")
ANALYSIS_DIR = os.path.join(ROOT_DIR, "analysis")
RESULTS_DIR = os.path.join(ANALYSIS_DIR, "results")
FIGURES_DIR = os.path.join(ANALYSIS_DIR, "figures")

os.makedirs(RESULTS_DIR, exist_ok=True)
os.makedirs(FIGURES_DIR, exist_ok=True)

# Colorblind-friendly academic palette
C_BLUE   = "#1F4E79"
C_ORANGE = "#D95F02"
C_GREEN  = "#2E7D32"
C_RED    = "#C62828"
C_PURPLE = "#6A1B9A"
C_GRAY   = "#546E7A"
C_TEAL   = "#00838F"
C_AMBER  = "#F57F17"

def apply_academic_style():
    plt.rcParams.update({
        "font.family": "serif",
        "font.serif": ["Times New Roman", "DejaVu Serif"],
        "font.size": 10.5,
        "axes.titlesize": 11.5,
        "axes.titleweight": "bold",
        "axes.labelsize": 10.5,
        "axes.labelweight": "bold",
        "xtick.labelsize": 9.5,
        "ytick.labelsize": 9.5,
        "legend.fontsize": 9.0,
        "legend.framealpha": 0.92,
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
