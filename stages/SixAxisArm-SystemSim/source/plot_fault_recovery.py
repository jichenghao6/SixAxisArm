"""Plot online fault recovery & non-home safe reset timelines from SystemSim traces."""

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
    rec = load_scenario(raw, "LoadedPowerLoss_OnlineRecovery")
    enc = load_scenario(raw, "EncoderFault_OnlineRecovery")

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

    fig, axes = plt.subplots(2, 2, figsize=(12.2, 7.8), layout="constrained")
    fig.suptitle("电气故障在线恢复与非零位安全复位全流程（先预励磁再松闸 → 减载放件 → 平滑回零）",
                 fontsize=14.5, fontweight="bold", color="#21384b")

    blue, teal, amber, red, gray = "#155c83", "#247d64", "#c27428", "#b2433d", "#6b7c87"
    pr = summary["LoadedPowerLoss_OnlineRecovery"]
    t_en = pr["ServosReEnabledTimeS"]
    t_brk = pr["BrakesReleasedTimeS"]

    # (0, 0) Bus voltage & bumpless pre-torque -> brake release handover window [5.5, 7.2] s
    ax = axes[0, 0]
    w = (rec["Time_s"] >= 5.50) & (rec["Time_s"] <= 7.20)
    t = rec["Time_s"][w]
    ax.plot(t, rec["Bus_V"][w], color=blue, lw=2.2, label="24 V 母线电压 (V)")
    ax.plot(t, 20.0 * rec["Enabled2"][w], color=teal, ls="--", lw=1.8, label="J2 伺服使能 (×20)")
    ax.plot(t, 16.0 * rec["BrakeRelease"][w], color=amber, ls="-.", lw=1.8, label="抱闸线圈通电松闸 (×16)")
    ax.axvline(t_en, color=teal, ls=":", lw=1.2)
    ax.axvline(t_brk, color=amber, ls=":", lw=1.2)
    ax.set(title=f"断电恢复与先建矩后松闸窗口（预励磁提前 {pr['PreTorqueLeadMs']:.0f} ms）",
           xlabel="仿真时间 (s)", ylabel="电压 / 逻辑电平", ylim=(-1, 26.5))
    ax.legend(frameon=False, loc="lower right", fontsize=8.4)

    # (0, 1) Full Cube Z & Grip Forces during recovery [5.5, 16.2] s
    ax = axes[0, 1]
    w2 = rec["Time_s"] >= 5.40
    t2 = rec["Time_s"][w2]
    ax.plot(t2, 1000.0 * rec["CubeZ_m"][w2], color=blue, lw=2.2, label="工件中心高度 (mm)")
    ax.plot(t2, 10.0 * rec["Jaw1N"][w2], color=teal, ls="-.", lw=1.7, label="指垫1夹持力 (×10 N)")
    ax.plot(t2, 10.0 * rec["TableN"][w2], color=amber, ls="--", lw=1.7, label="桌面支撑力 (×10 N)")
    ax.set(title=f"带载恢复全流程（接管下沉 {pr['HandoverSagMm']:.2f} mm，落点误差 {pr['PlacedAtTargetErrorMm']:.2f} mm）",
           xlabel="仿真时间 (s)", ylabel="高度 (mm) / 力 (×10 N)", ylim=(-4, 145))
    ax.legend(frameon=False, loc="center right", fontsize=8.5)

    # (1, 0) Sequencer states across LoadedPowerLoss_OnlineRecovery
    ax = axes[1, 0]
    w3 = rec["Time_s"] >= 5.40
    ax.step(rec["Time_s"][w3], rec["State"][w3], where="post", color=blue, lw=2.1, label="状态机 State")
    ax.step(rec["Time_s"][w3], 50.0 * rec["ResetAccepted"][w3], where="post", color=teal, ls="--", lw=1.6, label="有效 Reset (×50)")
    ax.set(title="状态机流转：200(锁存)→210(预励磁)→215/220/230/235→240(回零)→0→30",
           xlabel="仿真时间 (s)", ylabel="状态编号", ylim=(-10, 260))
    ax.legend(frameon=False, loc="lower left", fontsize=8.5)

    # (1, 1) Scenario 8: J5 Encoder dropout & online recovery
    ax = axes[1, 1]
    er = summary["EncoderFault_OnlineRecovery"]
    w4 = (enc["Time_s"] >= 2.20) & (enc["Time_s"] <= 6.80)
    t4 = enc["Time_s"][w4]
    ax.plot(t4, np.rad2deg(enc["ArmQ2_rad"][w4]), color=blue, lw=2.1, label="J2 关节角 (°)")
    ax.plot(t4, np.rad2deg(enc["ArmQ5_rad"][w4]), color=teal, ls="-.", lw=1.9, label="J5 关节角 (°)")
    ax.plot(t4, 40.0 * enc["J5Brake"][w4], color=red, ls="--", lw=1.5, label="J5 机械抱闸 (×40)")
    ax.set(title=f"J5 编码器掉线锁定与在线恢复（回零误差 {er['ReturnedHomeErrorDeg']:.3f}°）",
           xlabel="仿真时间 (s)", ylabel="关节角度 (°) / 抱闸状态")
    ax.legend(frameon=False, loc="best", fontsize=8.5)

    for ax in axes.flat:
        ax.spines[["top", "right"]].set_visible(False)
        ax.grid(alpha=0.25, ls=":")
        ax.set_axisbelow(True)

    fig.savefig(OUT / "system-fault-recovery.png", dpi=170)
    plt.close(fig)
    print(f"Saved {OUT / 'system-fault-recovery.png'}")


if __name__ == "__main__":
    main()
