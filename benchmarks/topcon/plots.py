"""Static research figures. All inputs come from the reported benchmark rows."""

import math

from report import AXES, MODES, STAGES, TARGETS


def save_figures(report, metrics):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    scenario = "static" if "static" in metrics else next(iter(metrics))
    datasets = metrics[scenario]
    dataset = "standard" if "standard" in datasets else next(iter(datasets))
    resolution = "pairs" if "pairs" in datasets[dataset] else "samples"
    group = datasets[dataset][resolution]

    def save(fig, title, name):
        fig.suptitle(f"{title}\n{report.label}", fontsize=10, fontweight="bold")
        fig.savefig(report.output / f"{name}.png", dpi=170)
        plt.close(fig)

    for metric in ("mae", "rmse"):
        fig, panels = plt.subplots(1, 2, sharey=True, figsize=(12, 5), layout="constrained")
        for mode, ax in zip(MODES, panels):
            for j, axis in enumerate(AXES):
                values = []
                for stage in STAGES:
                    value = group[mode][stage]["axes"][axis][metric]
                    values.append(value if value is not None else math.nan)
                ax.barh([i + (j - 1) * .23 for i in range(len(STAGES))], values, height=.22, label=axis.upper())
            ax.axvline(TARGETS[metric], color="#444444", linestyle="--", label="Target")
            ax.set(title=mode.capitalize(), xlabel=f"{metric.upper()} (°)", yticks=range(len(STAGES)),
                   yticklabels=STAGES)
            ax.grid(axis="x", alpha=.25)
        panels[0].invert_yaxis()
        panels[1].legend()
        save(fig, f"{metric.upper()} by filter · {scenario} / {dataset} / {resolution}", metric)

    fig, panels = plt.subplots(1, 3, figsize=(12, 4), layout="constrained")
    colors = plt.get_cmap("tab10").colors
    for i, (axis, ax) in enumerate(zip(AXES, panels)):
        pairs = []
        for stage, color in zip(STAGES, colors):
            observations = report.scatter[scenario, dataset, stage, "absolute"]
            if not observations:
                observations = [(reference, estimate) for _, reference, estimate, _
                                in report.traces[scenario][stage, "absolute"]]
            valid = [(r[i], e[i]) for r, e in observations if math.isfinite(r[i]) and math.isfinite(e[i])]
            if valid:
                x, y = zip(*valid)
                ax.scatter(x, y, color=color, alpha=.55, s=10, label=stage)
                pairs.extend(x + y)
        if pairs:
            lo, hi = min(pairs), max(pairs)
            ax.plot([lo, hi], [lo, hi], color=".4", linewidth=.8, linestyle="--")
        ax.set(title=axis.upper(), xlabel="Independent reference (°)", ylabel="Estimate (°)")
        ax.grid(alpha=.25)
    if panels[0].get_legend_handles_labels()[0]:
        panels[0].legend(fontsize=7)
    save(fig, f"Reference versus estimated angles · {scenario} / {dataset}", "reference_vs_estimate")

    for name, traces in report.traces.items():
        fig, panels = plt.subplots(3, 1, sharex=True, figsize=(9, 7), layout="constrained")
        mode = "relative" if name != "dynamic" else "absolute"
        for i, (axis, ax) in enumerate(zip(AXES, panels)):
            for stage, color in zip(STAGES, colors):
                rows = traces[stage, mode]
                if rows:
                    ax.plot([r[0] for r in rows], [r[3][i] for r in rows], color=color, linewidth=.8,
                            alpha=.8, label=stage)
            ax.axhline(0, color=".6", linewidth=.6)
            ax.set_ylabel(f"{axis.upper()} error (°)")
            ax.grid(alpha=.25)
        panels[0].legend(ncol=3, fontsize=7)
        panels[-1].set_xlabel("Seconds since first scored frame")
        save(fig, f"{mode.capitalize()} error versus time · {name}, repetition 1", f"error_time_{name}")
