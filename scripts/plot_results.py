#!/usr/bin/env python3
"""Turns the CSV and WAV output of rtdsp_demo into the figures used in the README.

Usage: python3 scripts/plot_results.py [results_dir] [output_dir]
Needs numpy and matplotlib. Only used for documentation; the C++ code doesn't depend on it.
"""

import csv
import sys
import wave
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import LinearSegmentedColormap

RESULTS = Path(sys.argv[1] if len(sys.argv) > 1 else "results")
OUT = Path(sys.argv[2] if len(sys.argv) > 2 else "docs/images")
OUT.mkdir(parents=True, exist_ok=True)

# Categorical colours in a fixed order, so the same slot always means the same thing.
SERIES = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"]
INK = "#191919"
INK2 = "#666666"
GRID = "#e6e6e6"
SHADE = "#efefef"
# Single-hue sequential ramp (light to dark blue) for the spectrograms.
BLUES = LinearSegmentedColormap.from_list(
    "blues", ["#ffffff", "#cce3fd", "#84b9f3", "#338ced", "#2370cd", "#1757ac", "#0e3d7e"]
)

plt.rcParams.update(
    {
        "font.size": 10,
        "axes.edgecolor": INK2,
        "axes.labelcolor": INK2,
        "axes.titlecolor": INK,
        "axes.titlesize": 11,
        "xtick.color": INK2,
        "ytick.color": INK2,
        "axes.grid": True,
        "grid.color": GRID,
        "grid.linewidth": 0.8,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "legend.frameon": False,
        "legend.labelcolor": INK,
        "lines.linewidth": 2.0,
        "savefig.dpi": 150,
        "figure.facecolor": "white",
    }
)


def read_csv(name):
    with open(RESULTS / name) as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


def read_wav(name):
    with wave.open(str(RESULTS / name)) as w:
        fs = w.getframerate()
        x = np.frombuffer(w.readframes(w.getnframes()), dtype="<i2").astype(np.float32) / 32768.0
    return x, fs


def filter_plot():
    d = read_csv("filter_responses.csv")
    f = d["freq"]
    fig, (a, b) = plt.subplots(1, 2, figsize=(11, 4), sharey=True)
    biquads = [
        ("lowpass_1k", "Lowpass 1 kHz (Q 0.707)"),
        ("highpass_300", "Highpass 300 Hz"),
        ("peaking_2k_+6", "Peaking EQ 2 kHz, +6 dB"),
        ("notch_50", "Notch 50 Hz (Q 10)"),
        ("butter4_lp_1k", "Butterworth 4th order, 1 kHz"),
    ]
    for i, (k, label) in enumerate(biquads):
        a.semilogx(f, d[k], color=SERIES[i], label=label)
    a.set_title("Biquad IIR filters")
    for i, (k, label) in enumerate([("fir_hamming_lp_2k", "Hamming window"), ("fir_blackman_lp_2k", "Blackman window")]):
        b.semilogx(f, d[k], color=SERIES[i], label=label)
    b.set_title("101-tap windowed-sinc FIR lowpass, 2 kHz")
    for ax in (a, b):
        ax.set_xlabel("Frequency (Hz)")
        ax.set_xlim(10, 8000)
        ax.set_ylim(-100, 12)
        ax.legend(loc="lower left", fontsize=9)
    a.set_ylabel("Magnitude (dB)")
    fig.tight_layout()
    fig.savefig(OUT / "filter_responses.png")
    plt.close(fig)


def spectrogram(ax, x, fs, title):
    n, hop = 512, 128
    win = np.hanning(n)
    frames = np.lib.stride_tricks.sliding_window_view(x, n)[::hop] * win
    S = 20 * np.log10(np.abs(np.fft.rfft(frames, axis=1)).T + 1e-6)
    t = np.arange(S.shape[1]) * hop / fs
    fr = np.fft.rfftfreq(n, 1 / fs)
    m = ax.pcolormesh(t, fr / 1000, S, cmap=BLUES, vmin=S.max() - 70, vmax=S.max(), shading="auto", rasterized=True)
    ax.set_title(title)
    ax.set_ylabel("kHz")
    ax.grid(False)
    return m


def noise_reduction_plot():
    clean, fs = read_wav("nr_clean.wav")
    noisy, _ = read_wav("nr_noisy.wav")
    den, _ = read_wav("nr_denoised.wav")
    seg = slice(0, int(4 * fs))
    fig, axes = plt.subplots(3, 1, figsize=(10, 7.5), sharex=True)
    spectrogram(axes[0], clean[seg], fs, "Clean speech-like signal")
    spectrogram(axes[1], noisy[seg], fs, "Noisy input (white noise, 5 dB SNR)")
    m = spectrogram(axes[2], den[seg], fs, "After noise reduction")
    axes[2].set_xlabel("Time (s)")
    fig.colorbar(m, ax=axes, label="Level (dB)", shrink=0.8)
    fig.savefig(OUT / "noise_reduction_spectrogram.png", bbox_inches="tight")
    plt.close(fig)


def shade_double_talk(ax, t, dt):
    on = dt > 0.5
    start = None
    for i, v in enumerate(on):
        if v and start is None:
            start = t[i]
        if (not v or i == len(on) - 1) and start is not None:
            ax.axvspan(start, t[i], color=SHADE, zorder=0, lw=0)
            start = None


def echo_plot():
    d = read_csv("aec_erle.csv")
    t = d["time"]
    fig, (a, b) = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
    shade_double_talk(a, t, d["double_talk"])
    a.plot(t, d["mic"], color=SERIES[0], label="Microphone (echo + near-end)")
    a.plot(t, d["out"], color=SERIES[1], label="After echo cancellation")
    a.set_ylabel("Level (dB)")
    a.set_title("Signal level, 100 ms windows (grey: double-talk detected)")
    a.legend(loc="lower left", fontsize=9)

    shade_double_talk(b, t, d["double_talk"])
    b.plot(t, d["erle_db"], color=SERIES[0])
    b.axhline(20, color=INK2, lw=1, ls="--")
    b.text(0.1, 21, "20 dB", color=INK2, fontsize=9)
    b.set_ylabel("ERLE (dB)")
    b.set_xlabel("Time (s)")
    b.set_title("Echo return loss enhancement")
    b.set_ylim(0, max(40, np.nanmax(d["erle_db"]) + 5))
    fig.tight_layout()
    fig.savefig(OUT / "echo_cancellation.png")
    plt.close(fig)


if __name__ == "__main__":
    filter_plot()
    noise_reduction_plot()
    echo_plot()
    print(f"figures written to {OUT}/")
