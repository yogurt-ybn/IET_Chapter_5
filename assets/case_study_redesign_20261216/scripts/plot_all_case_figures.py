"""Rebuild all book figures from the packaged observations. Never trim the canvas."""

import argparse
from pathlib import Path

import matplotlib as mpl
import numpy as np

mpl.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator

ROOT = Path(__file__).resolve().parents[1]
for font in Path("/usr/share/fonts/truetype/msttcorefonts").glob("Times_New_Roman*.ttf"):
    fm.fontManager.addfont(font)
fm.findfont("Times New Roman", fallback_to_default=False)
plt.rcParams.update(
    {
        "font.family": "Times New Roman",
        "mathtext.fontset": "stix",
        "font.size": 7.5,
        "axes.labelsize": 7.5,
        "axes.titlesize": 7.5,
        "xtick.labelsize": 6.8,
        "ytick.labelsize": 6.8,
        "legend.fontsize": 6.8,
        "legend.frameon": False,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.linewidth": 0.7,
        "lines.linewidth": 1.02,
        "xtick.major.width": 0.7,
        "ytick.major.width": 0.7,
        "xtick.major.size": 2.3,
        "ytick.major.size": 2.3,
        "xtick.major.pad": 2,
        "ytick.major.pad": 2,
        "axes.labelpad": 2,
        "path.simplify": False,
        "pdf.fonttype": 42,
        "savefig.dpi": 600,
    }
)
N, B, G, R, F, S = "#1B2A41", "#2B5B84", "#3B7D23", "#A63A3A", "#4A5568", "#E2E8F0"


def data(k):
    with np.load(ROOT / "raw_data" / (k + ".npz")) as a:
        return dict(a)


def style(c):
    return dict(
        color=c,
        ls={B: (0, (5, 2)), R: (0, (2, 1.4)), F: "--"}.get(c, "-"),
        lw=0.75 if c == F else 1.02,
    )


def draw(ax, z, y, c):
    ax.plot(z["t"], y, **style(c))


def grid(names, legend=(), height=3.42):
    rows = len(names) // 2
    fig, axes = plt.subplots(rows, 2, figsize=(4.657, height), squeeze=False)
    fig.subplots_adjust(
        left=0.105,
        right=0.978,
        bottom=0.112,
        top=0.86 if legend else 0.924,
        hspace=0.72 if rows == 3 else 0.55,
        wspace=0.38,
    )
    axes = axes.ravel()
    for i, (a, name) in enumerate(zip(axes, names)):
        a.set_title("(" + chr(97 + i) + ")  " + name, loc="left", pad=3)
        a.grid(axis="y", color="#BECAD4", alpha=0.35, lw=0.55)
        a.set_axisbelow(True)
        a.margins(x=0.012, y=0.11)
        a.yaxis.set_major_locator(MaxNLocator(3, min_n_ticks=2))
        a.xaxis.set_major_locator(MaxNLocator(5, steps=[1, 2, 2.5, 5, 10]))
        if i >= len(axes) - 2:
            a.set_xlabel("Time (s)")
    if legend:
        fig.legend(
            [Line2D([], [], **style(c)) for _, c in legend],
            [s for s, _ in legend],
            loc="upper center",
            ncol=len(legend),
            borderaxespad=0.15,
            columnspacing=1.35,
            handlelength=2.4,
        )
    return fig, axes


def save(fig, n):
    out = ROOT / "figures"
    out.mkdir(exist_ok=True)
    fig.canvas.draw()
    for ax in fig.axes:
        b = ax.get_tightbbox(fig.canvas.get_renderer())
        if b.xmin < 0 or b.ymin < 0 or b.xmax > fig.bbox.width or b.ymax > fig.bbox.height:
            print("check bounds", n, b)
    for ext in ("png", "pdf"):
        fig.savefig(
            out / f"Figure_5_{n}.{ext}",
            dpi=600,
            metadata={"CreationDate": None} if ext == "pdf" else None,
        )
    plt.close(fig)


def note(a, s, loc=(0.97, 0.92), c=F):
    a.text(*loc, s, transform=a.transAxes, fontsize=6.7, ha="right", va="top", color=c)


def legend(a, *names):
    a.legend(
        names,
        loc="best",
        handlelength=1.6,
        borderaxespad=0.05,
        labelspacing=0.12,
        handletextpad=0.4,
    )


def rms(x):
    return np.sqrt(np.mean(np.sum(x[:, :, :3] ** 2, 2), axis=0))


def learning():
    f, a = grid(
        [
            "Wind, force label and estimate (N)",
            "Wind, rollout RMS (cm)",
            "Wind, position error (cm)",
            "Calm, full-model RMS (cm)",
        ],
        [("Rigid", R), ("Drag", B), ("GP", N), ("Force label", F)],
    )
    v = data("ii1_validation")
    a[0].plot(v["label_t"], v["lab_B"][:, 0], **style(F))
    for k, c in [("nominal", R), ("drag", B), ("gp", N)]:
        a[0].plot(v["label_t"], v[k + "_B"][:, 0], **style(c))
        a[1].plot(v["horizon_t"], 100 * rms(v[k]), **style(c))
        z = data("ii1_" + k + "_0")
        draw(a[2], z, z["error"] * 100, c)
    note(a[0], "Body x")
    a[0].set_xlabel("Flight time (s)")
    a[1].set_xlabel("Prediction time (s)")
    a[3].set_xlabel("Prediction time (s)")
    v = data("ii1_full_validation")
    for k, c in [("old", R), ("wide", B), ("nonlinear", G)]:
        a[3].plot(v["horizon_t"], 100 * rms(v[k]), **style(c))
    legend(a[3], "Narrow, linear", "Wide, linear", "Wide, structured")
    save(f, 24)
    f, a = grid(
        [
            "Diagnostic, position error (cm)",
            "Test, position error (cm)",
            "Test, tilt (deg)",
            "Test, motor at limit",
        ],
        [("Narrow", F), ("Wide", R), ("Wide + preview", B), ("Structured + preview", N)],
    )
    for idx, (k, c) in enumerate(
        [
            ("old_mpc", F),
            ("wide_linear_same_mpc", R),
            ("wide_linear_preview", B),
            ("wide_nonlinear", N),
        ]
    ):
        for i, route in enumerate(("agile_course", "heldout_turn")):
            z = data("ii1_full_" + route + "_" + k)
            draw(a[i], z, z["error"] * 100, c)
            if i:
                draw(a[2], z, z["tilt_deg"], c)
                a[3].plot(z["t"], idx + 0.62 * z["saturation"].any(1), **style(c))
                if idx in (1, 2):
                    for ax, y in [
                        (a[1], z["error"][-1] * 100),
                        (a[2], z["tilt_deg"][-1]),
                        (a[3], idx + 0.62 * z["saturation"][-1].any()),
                    ]:
                        ax.plot(z["t"][-1], y, marker="x", color=c, ms=5)
    a[2].axhline(np.degrees(1.1), **style(F))
    a[3].set_yticks([0, 1, 2, 3], ["1", "2", "3", "4"])
    for ax in a:
        ax.set_xlabel("Time (s)")
    save(f, "24_S")

    f, a = grid(
        [
            "Mean episode return",
            "Training RMS (cm)",
            "Calm, position error (cm)",
            "Crosswind, position error (cm)",
            "Traversal RMS by seed (cm)",
            "Compute time (ms, log scale)",
        ],
        [("PPO", B), ("PPO + DR", G)],
        3.6,
    )
    pooled = []
    for dr, c in enumerate((B, G)):
        for seed in (731, 732, 733):
            h = np.load(ROOT / "models" / f"actor_{dr}_{seed}.npz")["history"]
            for i in range(2):
                a[i].plot(h[:, 0] / 1e6, h[:, i + 1] * (100 if i else 1), alpha=0.72, **style(c))
                a[i].set_xlabel("")
            y = []
            for j, mode in enumerate(("calm", "crosswind")):
                z = data(f"ii2_{mode}_{dr}_{seed}")
                a[2 + j].plot(z["t"], 100 * z["error"], alpha=0.83, **style(c))
                m = (z["t"] >= 1) & (z["t"] <= 13)
                t = z["t"][m]
                y.append(np.sqrt(np.trapezoid(z["error"][m] ** 2, t) / (t[-1] - t[0])) * 100)
                pooled.extend(z["actor_ms"])
            a[4].scatter(
                np.arange(2) + (dr - 0.5) * 0.22, y, s=10, marker="o" if not dr else "^", color=c
            )
    a[0].set_title("(a)  Return vs steps (million)", loc="left")
    a[1].set_title("(b)  RMS (cm) vs steps (million)", loc="left")
    a[2].set_title("(c)  Calm, error (cm) vs time (s)", loc="left")
    a[3].set_title("(d)  Wind, error (cm) vs time (s)", loc="left")
    a[3].axvspan(2, 11, facecolor=S, zorder=-1)
    a[4].set_xticks([0, 1], ["Calm", "Wind"])
    a[4].set_xlim(-0.45, 1.45)
    a[4].axhline(10, **style(F))
    a[4].set_xlabel("10 cm acceptance threshold")
    a[5].set_yscale("log")
    for i, s in enumerate(
        [pooled]
        + [
            np.hstack([data(f"ii1_{k}_{r}")["solve_time_ms"] for r in (0, 1)])
            for k in ("nominal", "gp")
        ]
    ):
        y = np.nanpercentile(s, [50, 95, 100])
        a[5].plot([i] * 3, y, color=N)
        for v, marker in zip(y, "os^"):
            a[5].plot(i, v, marker=marker, ms=3, color=N)
    a[5].set_xticks([0, 1, 2], ["Actor", "Rigid", "GP"])
    a[5].set_xlim(-0.48, 2.48)
    a[5].set_yticks([0.01, 1, 100], ["0.01", "1", "100"])
    a[5].set_xlabel("Circle, square, triangle = P50, P95, max")
    save(f, 25)
    f, a = grid(
        [
            "Thrust-axis tilt (deg)",
            "Pitch moment (N m)",
            "Moment correction (N m)",
            "Position error (m)",
        ],
        [("Unfiltered", R), ("Filtered", N), ("Candidate", B), ("30° limit", F)],
    )
    for mode, c in [(0, R), (2, N)]:
        z = data(f"ii3_limit_{mode}_731")
        a[0].plot(
            z["physics_t"],
            np.degrees(np.arccos(np.clip(z["physics_R"][:, 2, 2], -1, 1))),
            **style(c),
        )
        draw(a[3], z, z["error"], c)
    a[0].axhline(30, **style(F))
    draw(a[1], z, z["tau_cand"][:, 1], B)
    draw(a[1], z, z["tau_c"][:, 1], N)
    draw(a[2], z, np.linalg.norm(z["tau_c"] - z["tau_cand"], axis=1), N)
    for i, c in [(0, F), (1, B), (2, G)]:
        a[2].plot(
            z["t"],
            np.where(z["filter_mode"] == i, -0.026, np.nan),
            ls="",
            marker="|",
            ms=3,
            color=c,
        )
    a[2].set_ylim(bottom=-0.045)
    for x, color, l in [(0.29, F, "Pass"), (0.62, B, "Project"), (0.98, G, "Backup")]:
        note(a[2], l, (x, 0.98), color)
    a[2].set_ylim(top=a[2].get_ylim()[1] * 1.19)
    for ax in a[1:3]:
        ax.set_xlim(1.8, 4.4)
    a[0].set_xlabel("Time (s)")
    a[1].set_xlabel("Time (s)")
    save(f, 26)


def classic():
    f, a = grid(
        [
            "PID, position (m)",
            "PID, velocity (m/s)",
            "PID, pitch (deg)",
            "PID, motor PWM",
            "LQR, position (m)",
            "LQR, pitch moment (mN m)",
        ],
        [("Target", F), ("PID", N), ("LQR 0.5", B), ("LQR 8", G), ("LQR 160", R)],
        3.6,
    )
    z = data("i1_pid_matched")
    for ax, ref, y in zip(a, ("p_d", "v_c", "pitch_d"), ("p", "v", "pitch")):
        draw(ax, z, z[ref].reshape(len(z["t"]), -1)[:, 0], F)
        draw(ax, z, z[y].reshape(len(z["t"]), -1)[:, 0], N)
    a[2].axvline(z["t"][z["pitch_d"] < 0][0], **style(F))
    a[2].annotate(
        "Brake",
        xy=(2.34, 6),
        xytext=(3.6, 9),
        fontsize=6.7,
        arrowprops=dict(arrowstyle="->", lw=0.7, color=F),
    )
    for j, c in enumerate((N, G, B, R)):
        draw(a[3], z, z["pwm"][:, j], c)
    a[3].set_title("(d)  PWM, 1 ≈ 3 and 2 ≈ 4", loc="left")
    draw(a[4], z, z["p_d"][:, 0], F)
    for k, c in [("low", B), ("base", G), ("high", R)]:
        z = data("i1_" + k)
        draw(a[4], z, z["p"][:, 0], c)
        draw(a[5], z, z["tau_c"][:, 1] * 1000, c)
    for ax in a:
        ax.set_xlim(0.8, 5.8)
    save(f, 15)
    f, a = grid(
        [
            "Slow, position error (cm)",
            "Fast, position error (cm)",
            "Slow, tilt (deg)",
            "Fast, tilt (deg)",
        ],
        [("Cascaded PID", R), ("LQR", B), ("Geometric", N)],
    )
    for i, s in enumerate(("slow", "fast")):
        for m, c in [("pid", R), ("lqr", B), ("geometric", N)]:
            z = data("i2_slow_pid_matched" if (s, m) == ("slow", "pid") else f"i2_{s}_{m}_0")
            draw(a[i], z, z["error"] * 100, c)
            draw(a[i + 2], z, z["tilt_deg"], c)
        a[i].set_xlabel("Time (s)")
    save(f, 16)
    f, a = grid(
        [
            "Position error (cm)",
            "Estimated x force (N)",
            "Commanded pitch (deg)",
            "Largest motor step (× 1000)",
        ],
        [("Off", R), ("5 rad/s", B), ("30 rad/s", G)],
    )
    for k, c in [("off", R), ("base", B), ("high_matched", G)]:
        z = data("i3_" + k)
        draw(a[0], z, z["error"] * 100, c)
        if k != "off":
            draw(a[1], z, z["d_f_hat"][:, 0], c)
        draw(a[2], z, z["pitch_d"], c)
        a[3].plot(z["t"][1:], np.abs(np.diff(z["pwm"], axis=0)).max(axis=1) * 1000, **style(c))
    for ax in a:
        ax.axvspan(7, 9, color=S, zorder=-1)
        ax.set_xlim(6.5, 11.5)
        ax.set_xlabel("Time (s)")
    save(f, 17)
    f, a = grid(
        [
            "Position (m)",
            "Velocity along x (m/s)",
            "Position error (m)",
            "Velocity near bound (m/s)",
        ],
        [("Reference", F), ("Bounds off", R), ("Bounds on", N), ("Component bound", B)],
    )
    z = data("i4a_on_0")
    for ax, k in zip(a, ["p_d", "v_d"]):
        draw(ax, z, z[k][:, 0], F)
    for k, c in [("off", R), ("on", N)]:
        z = data("i4a_" + k + "_0")
        draw(a[0], z, z["p"][:, 0], c)
        draw(a[1], z, z["v"][:, 0], c)
        draw(a[2], z, z["error"], c)
    draw(a[3], z, z["v"][:, 0], N)
    for ax in (a[1], a[3]):
        ax.axhline(float(z["vx_limit"]), color=B, lw=0.75, ls="--")
    for ax in a[:3]:
        ax.set_xlim(1, 10.5)
        ax.set_xlabel("Time (s)")
    a[3].set_xlim(3.4, 6.8)
    a[3].set_ylim(0.28, 0.353)
    save(f, 18)
    f, a = grid(
        [
            "Position error (cm)",
            "Thrust-axis tilt (deg)",
            "Linear MPC, LQR backup",
            "Solver time per update (ms)",
        ],
        [("Linear MPC + LQR", B), ("NMPC", N), ("Time limit hit", R)],
    )
    for k, c in [("mpc", B), ("nmpc", N)]:
        z = data("i4b_" + k + "_0")
        draw(a[0], z, 100 * z["error"], c)
        draw(a[1], z, z["tilt_deg"], c)
        m = z["solved"]
        a[3].plot(z["t"][m], z["solve_time_ms"][m], **style(c))
        if k == "mpc":
            a[2].step(z["t"], z["backup_active"].astype(float), where="post", color=B)
            timeouts = m & (z["solver_status"] == "run time limit reached")
            for ax, h in [(a[2], np.ones(sum(timeouts))), (a[3], z["solve_time_ms"][timeouts])]:
                ax.scatter(z["t"][timeouts], h, color=R, s=5, zorder=4)
            a[2].set_yticks([0, 1], ["Off", "On"])
    for ax in a[:2]:
        ax.set_xlabel("Time (s)")
    save(f, 19)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--case", choices=["I", "II", "both"], default="both")
    case = p.parse_args().case
    if case != "I":
        learning()
    if case != "II":
        classic()
