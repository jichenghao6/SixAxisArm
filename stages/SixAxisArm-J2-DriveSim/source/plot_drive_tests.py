"""Plot measured Simscape traces for the original cycle and a J2 power loss."""

import json
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties, fontManager
import numpy as np


OUTPUT=Path(__file__).resolve().parents[1]/"output"


def main():
    summary=json.loads((OUTPUT/"j2_drive_validation.json").read_text(encoding="utf-8-sig"))
    replay=np.genfromtxt(OUTPUT/"j2_drive_replay.csv",delimiter=",",names=True)
    fault=np.genfromtxt(OUTPUT/"j2_power_loss.csv",delimiter=",",names=True)
    font_name="DejaVu Sans"
    for fp in (Path("C:/Windows/Fonts/msyh.ttc"), Path("/System/Library/Fonts/PingFang.ttc"), Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")):
        if fp.exists():
            fontManager.addfont(str(fp))
            font_name=FontProperties(fname=str(fp)).get_name()
            break
    plt.rcParams.update({"font.family":font_name,
                         "axes.unicode_minus":False,"axes.labelcolor":"#293746",
                         "axes.titleweight":"bold","axes.titlesize":11.4})
    fig,axes=plt.subplots(2,2,figsize=(11.0,7.4),layout="constrained")
    fig.suptitle("J2 带驱动限制的取放与掉电试验",fontsize=16,fontweight="bold",color="#21384b")
    t=replay["Time_s"]
    blue,amber,gray,red="#155c83","#b3692d","#637581","#a94943"
    ax=axes[0,0]
    ax.plot(t,1000*replay["GT3CubeHeight_m"],color=blue,lw=2.4,label="GT3 候选")
    ax.plot(t,1000*replay["HTDCubeHeight_m"],color=amber,ls="--",lw=1.65,label="原 HTD")
    ax.plot(t,1000*replay["FrictionlessCubeHeight_m"],color=gray,ls=":",lw=1.75,label="关闭指垫摩擦")
    ax.set(title="120 g 方块高度",xlabel="时间（s）",ylabel="方块中心高度（mm）")
    ax.legend(frameon=False,loc="upper right",fontsize=9)

    ax=axes[0,1]
    ax.plot(t,np.abs(replay["GT3Motor_Nm"]),color=blue,lw=2,label="GT3 工况电机扭矩")
    ax.plot(t,np.abs(replay["LimitedMotor_Nm"]),color=red,ls="--",lw=1.6,label="故意降限矩对照")
    ax.plot(t,replay["GT3MotorCeiling_Nm"],color=gray,ls=":",lw=1.4,label="正常电机扭矩上限")
    ax.set(title="电机扭矩与限幅",xlabel="时间（s）",ylabel="电机扭矩绝对值（N·m）")
    ax.set_ylim(0,.41)
    ax.legend(frameon=False,loc="upper right",fontsize=8.8)

    since=1000*(fault["Time_s"]-3.85)
    enabled=summary["BrakeScenario"]["RelativeEngagementDelayMs"]
    visible=since>=-24
    at=np.argmin(abs(since))
    for ax,withBrake,withoutBrake,ordered,htdBrake,title,unit in [
        (axes[1,0],"BrakeJ2_deg","NoBrakeJ2_deg","ControlledJ2_deg","HTDBrakeJ2_deg",
         "J2 停机时的关节位移","角度变化（°）"),
        (axes[1,1],"BrakeCubeZ_m","NoBrakeCubeZ_m","ControlledCubeZ_m","HTDBrakeCubeZ_m",
         "J2 停机时的工件下降量","下降量（mm）")]:
        multiplier=1000 if withBrake.endswith("_m") else 1
        sign=-1 if withBrake.endswith("_m") else 1
        for series,color,style,label in [(withBrake,blue,"-","GT3 掉电抱闸"),
                                         (withoutBrake,red,"-","无抱闸"),
                                         (ordered,"#298568","-.","先抱闸后断电"),
                                         (htdBrake,amber,"--","原 HTD 掉电抱闸")]:
            y=sign*multiplier*(fault[series]-fault[series][at])
            ax.plot(since[visible],y[visible],color=color,ls=style,lw=1.8,label=label)
        ax.axvline(enabled,color=gray,lw=1.3,ls=":",label=f"抱闸接合 {enabled:.0f} ms")
        ax.set(title=title,xlabel="收到停机指令或掉电后（ms）",ylabel=unit)
        ax.legend(frameon=False,loc="best",fontsize=8.8)
    for ax in axes.flat:
        ax.spines[["top","right"]].set_visible(False)
        ax.grid(alpha=.23,ls=":")
        ax.set_axisbelow(True)
    fig.savefig(OUTPUT/"j2-drive-validation.png",dpi=170)
    plt.close(fig)


if __name__=="__main__":
    main()
