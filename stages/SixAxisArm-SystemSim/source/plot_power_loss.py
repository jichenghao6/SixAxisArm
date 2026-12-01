"""Plot fail-safe vs. legacy loaded power-loss comparison from SystemSim traces."""

import json
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties, fontManager
import numpy as np


OUT = Path(__file__).resolve().parents[1] / "output"


def load_scenario(rows, name):
    return rows[rows["Scenario"] == name]


def main():
    summary = json.loads((OUT / "system_validation.json").read_text(encoding="utf-8-sig"))
    raw = np.genfromtxt(OUT / "system_trace.csv", delimiter=",", names=True, dtype=None, encoding="utf-8-sig")
    fs = load_scenario(raw, "LoadedPowerLoss")
    leg = load_scenario(raw, "LoadedPowerLoss_NoFailSafe")

    font_candidates = [
        Path("C:/Windows/Fonts/msyh.ttc"),
        Path("/System/Library/Fonts/PingFang.ttc"),
        Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"),
    ]
    font_name = "DejaVu Sans"
    for fp in font_candidates:
        if fp.exists():
            fontManager.addfont(str(fp))
            font_name = FontProperties(fname=str(fp)).get_name()
            break
    plt.rcParams.update({
        "font.family": font_name,
        "axes.unicode_minus": False,
        "axes.labelcolor": "#293746",
        "axes.titleweight": "bold",
        "axes.titlesize": 11.2,
    })

    fig, axes = plt.subplots(2, 2, figsize=(11.4, 7.6), layout="constrained")
    fig.suptitle("带载断电防坠落对比（多轴抱闸 + 丝杆自锁 + 欠压先抱后切）",
                 fontsize=15.5, fontweight="bold", color="#21384b")

    cut_t = summary["LoadedPowerLoss"]["CutTimeS"]
    t_fs = fs["Time_s"] - cut_t
    t_leg = leg["Time_s"] - cut_t
    vis_fs = (t_fs >= -0.04) & (t_fs <= 1.25)
    vis_leg = (t_leg >= -0.04) & (t_leg <= 1.25)

    blue, red, teal, amber, gray = "#155c83", "#b2433d", "#247d64", "#c27428", "#6b7c87"

    # (0, 0) Bus voltage & brake/disable markers
    ax = axes[0, 0]
    ax.plot(t_fs[vis_fs] * 1000, fs["Bus_V"][vis_fs], color=blue, lw=2.3, label="改进方案母线电压")
    ax.plot(t_leg[vis_leg] * 1000, leg["Bus_V"][vis_leg], color=red, ls="--", lw=1.8, label="原方案母线电压")
    ax.axhline(22.0, color=teal, ls=":", lw=1.2, label="早衰检测 22.0 V")
    ax.axhline(18.0, color=gray, ls=":", lw=1.2, label="UVLO 18.0 V")
    b_ms = (summary["LoadedPowerLoss"]["J2BrakeEngageTimeS"] - cut_t) * 1000
    d_ms = summary["LoadedPowerLoss"]["HoldUpMs"]
    ax.axvline(b_ms, color=teal, ls="-.", lw=1.4, label=f"J2–J5 抱闸闭合 {b_ms:.0f} ms")
    ax.axvline(d_ms, color=amber, ls="-.", lw=1.4, label=f"全路断电关断 {d_ms:.0f} ms")
    ax.set(title="24 V 母线放电与抱闸时序", xlabel="断电后时间（ms）", ylabel="母线电压（V）", ylim=(0, 25.5))
    ax.legend(frameon=False, loc="lower left", fontsize=8.4)

    # (0, 1) Cube height
    ax = axes[0, 1]
    ax.plot(t_fs[vis_fs] * 1000, 1000 * fs["CubeZ_m"][vis_fs], color=blue, lw=2.4, label="改进方案（全抱闸+自锁）")
    ax.plot(t_leg[vis_leg] * 1000, 1000 * leg["CubeZ_m"][vis_leg], color=red, ls="--", lw=1.9, label="原方案（仅J2抱闸）")
    ax.set(title="120 g 工件中心高度", xlabel="断电后时间（ms）", ylabel="方块中心高度（mm）", ylim=(10, 132))
    ax.legend(frameon=False, loc="center right", fontsize=9)

    # (1, 0) Jaw normal forces
    ax = axes[1, 0]
    ax.plot(t_fs[vis_fs] * 1000, fs["Jaw1N"][vis_fs], color=blue, lw=2.3, label="改进方案 Jaw1 法向力")
    ax.plot(t_fs[vis_fs] * 1000, fs["Jaw2N"][vis_fs], color=teal, ls="-.", lw=1.7, label="改进方案 Jaw2 法向力")
    ax.plot(t_leg[vis_leg] * 1000, leg["Jaw1N"][vis_leg], color=red, ls="--", lw=1.9, label="原方案 Jaw1 法向力")
    ax.axhline(2.0, color=gray, ls=":", lw=1.2, label="夹持门槛 2.0 N")
    ax.set(title="断电后夹爪指垫夹持力", xlabel="断电后时间（ms）", ylabel="法向力（N）", ylim=(-0.3, 8.2))
    ax.legend(frameon=False, loc="center right", fontsize=8.6)

    # (1, 1) J2 & J3 angular drift
    ax = axes[1, 1]
    idx_cut_fs = np.argmin(np.abs(t_fs))
    idx_cut_leg = np.argmin(np.abs(t_leg))
    for col, lbl, c, ls in [
        ("ArmQ2_rad", "改进 J2 位移", blue, "-"),
        ("ArmQ3_rad", "改进 J3 位移", teal, "-."),
    ]:
        y = np.rad2deg(fs[col] - fs[col][idx_cut_fs])
        ax.plot(t_fs[vis_fs] * 1000, y[vis_fs], color=c, ls=ls, lw=2.1, label=lbl)
    for col, lbl, c, ls in [
        ("ArmQ2_rad", "原方案 J2 位移", amber, "--"),
        ("ArmQ3_rad", "原方案 J3 位移", red, ":"),
    ]:
        y = np.rad2deg(leg[col] - leg[col][idx_cut_leg])
        ax.plot(t_leg[vis_leg] * 1000, y[vis_leg], color=c, ls=ls, lw=1.9, label=lbl)
    ax.set(title="断电后肩/肘关节角位移", xlabel="断电后时间（ms）", ylabel="相对断电时刻角变化（°）")
    ax.legend(frameon=False, loc="best", fontsize=8.6)

    for ax in axes.flat:
        ax.spines[["top", "right"]].set_visible(False)
        ax.grid(alpha=0.25, ls=":")
        ax.set_axisbelow(True)

    fig.savefig(OUT / "system-power-loss-comparison.png", dpi=170)
    plt.close(fig)
    print(f"Saved {OUT / 'system-power-loss-comparison.png'}")


if __name__ == "__main__":
    main()
