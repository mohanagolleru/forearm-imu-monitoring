import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

GYRO_COUNTS_PER_DPS = 65.5
ACCEL_COUNTS_PER_G = 8192
ONSET_THRESHOLD_DPS = 40
ONSET_HOLD_SAMPLES = 10
BAND_WINDOW_S = 6.0
GRID_STEP_S = 0.01


def load_trial(path):
    data = pd.read_csv(path, encoding="utf-8-sig")
    data.columns = [name.split("/")[-1] for name in data.columns]
    time_s = (data["t_ms"] - data["t_ms"].iloc[0]) / 1000
    speed = np.sqrt(data["gx"] ** 2 + data["gy"] ** 2 + data["gz"] ** 2) / GYRO_COUNTS_PER_DPS
    return data, time_s.to_numpy(), speed.to_numpy()


def movement_onset(time_s, speed):
    above = (speed > ONSET_THRESHOLD_DPS).astype(int)
    held = np.convolve(above, np.ones(ONSET_HOLD_SAMPLES, dtype=int), "valid")
    index = np.flatnonzero(held == ONSET_HOLD_SAMPLES)
    return time_s[index[0]] if index.size else np.nan


def summarize(trials):
    rows = []
    for trial_id, (data, time_s, speed) in trials.items():
        steps = np.diff(data["t_ms"])
        rows.append({
            "trial": trial_id,
            "samples": len(data),
            "continuous": bool((np.diff(data["seq"]) == 1).all()),
            "min_step_ms": steps.min(),
            "max_step_ms": steps.max(),
            "length_s": time_s[-1],
            "peak_dps": speed.max(),
            "onset_s": movement_onset(time_s, speed),
            "max_gyro_axis_dps": data[["gx", "gy", "gz"]].abs().to_numpy().max() / GYRO_COUNTS_PER_DPS,
            "max_accel_axis_g": data[["ax", "ay", "az"]].abs().to_numpy().max() / ACCEL_COUNTS_PER_G,
        })
    return pd.DataFrame(rows).set_index("trial")


def coefficient_of_variation(values):
    return 100 * values.std(ddof=1) / values.mean()


def report(table):
    print(table.round(3).to_string())
    print()
    print(f"Complete files: {len(table)} ({table['samples'].sum()} samples)")
    print(f"Sequence numbers continuous: {table['continuous'].all()}")
    print(f"Sampling interval: {table['min_step_ms'].min()} to {table['max_step_ms'].max()} ms")
    print(f"Largest gyroscope reading: {table['max_gyro_axis_dps'].max():.0f} deg/s")
    print(f"Largest accelerometer reading: {table['max_accel_axis_g'].max():.2f} g")
    print(f"Peak turning speed: mean {table['peak_dps'].mean():.1f} deg/s, CV {coefficient_of_variation(table['peak_dps']):.0f}%")
    print(f"Recording length: mean {table['length_s'].mean():.2f} s, CV {coefficient_of_variation(table['length_s']):.0f}%")
    print(f"Movement onset after Start click: {table['onset_s'].min():.1f} to {table['onset_s'].max():.1f} s")


def plot_reference_bands(trials, output):
    grid = np.arange(0, BAND_WINDOW_S + GRID_STEP_S / 2, GRID_STEP_S)
    resampled = {trial_id: np.interp(grid, time_s, speed) for trial_id, (_, time_s, speed) in trials.items()}
    y_max = max(speed.max() for _, _, speed in trials.values()) * 1.05
    x_max = max(time_s[-1] for _, time_s, _ in trials.values())
    fig, axes = plt.subplots(3, 5, figsize=(15, 7.5), sharex=True, sharey=True)
    for axis, (trial_id, (_, time_s, speed)) in zip(axes.flat, trials.items()):
        others = np.array([values for other_id, values in resampled.items() if other_id != trial_id])
        low, median, high = np.percentile(others, [25, 50, 75], axis=0)
        current = resampled[trial_id]
        axis.fill_between(grid, low, high, color="#cfe5d8", linewidth=0, label="Middle 50% of the other 14 trials")
        axis.fill_between(grid, high, current, where=current > high, color="#d9534f", alpha=0.5, linewidth=0, label="Above that range")
        axis.fill_between(grid, current, low, where=current < low, color="#5b7db1", alpha=0.5, linewidth=0, label="Below that range")
        axis.plot(grid, median, "--", color="#1f6b45", linewidth=1.2, label="Median of the other 14 trials")
        axis.plot(time_s, speed, color="#1f2933", linewidth=1, label="Trial")
        axis.set_title(f"Trial {trial_id:02d}   peak {speed.max():.0f} deg/s", fontsize=10, loc="left")
        axis.set_xlim(0, x_max)
        axis.set_ylim(0, y_max)
        axis.grid(color="#e6e9ed", linewidth=0.6)
    handles, labels = axes.flat[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="upper center", ncol=5, frameon=False)
    fig.supxlabel("Time from Start click (s)")
    fig.supylabel("Forearm turning speed (deg/s)", x=0.005)
    fig.tight_layout(rect=(0.015, 0, 1, 0.94))
    fig.savefig(output, dpi=200)


def main():
    parser = argparse.ArgumentParser(description="Analyze forearm IMU phone-transfer trials.")
    parser.add_argument("csv_folder", type=Path)
    parser.add_argument("--figure", type=Path, default=Path("figure_5.png"))
    args = parser.parse_args()

    trials = {}
    for path in sorted(args.csv_folder.glob("*.csv")):
        data, time_s, speed = load_trial(path)
        trials[int(data["trial_id"].iloc[0])] = (data, time_s, speed)
    trials = dict(sorted(trials.items()))

    report(summarize(trials))
    plot_reference_bands(trials, args.figure)
    print(f"\nSaved {args.figure}")


if __name__ == "__main__":
    main()
