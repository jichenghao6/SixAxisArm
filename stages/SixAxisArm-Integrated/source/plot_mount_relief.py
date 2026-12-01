"""Plot a section through the actual SolidWorks tessellations of the mount."""

from pathlib import Path
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.font_manager import fontManager, FontProperties
import numpy as np

from merge_groups import GEOMETRY, ROOT, SOURCE, read_json, read_mesh


def section(triangles, x=.0004):
    segments = []
    for triangle in triangles:
        signed = triangle[:, 0]-x
        if signed.min() >= 0 or signed.max() <= 0:
            continue
        points = []
        for i, j in ((0,1),(1,2),(2,0)):
            if signed[i]*signed[j] < 0:
                fraction = -signed[i]/(signed[j]-signed[i])
                points.append(triangle[i,1:]+fraction*(triangle[j,1:]-triangle[i,1:]))
        if len(points)==2:
            segments.append(np.array(points)*1000)
    return segments


def main():
    fontsize = 11
    font_name = "DejaVu Sans"
    for fp in (Path("C:/Windows/Fonts/msyh.ttc"), Path("/System/Library/Fonts/PingFang.ttc"), Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")):
        if fp.exists():
            fontManager.addfont(str(fp))
            font_name = FontProperties(fname=str(fp)).get_name()
            break
    plt.rcParams.update({"font.family":font_name,
                         "font.size":fontsize, "axes.unicode_minus":False})
    install = read_json(SOURCE/"integration-layout.json")
    parts = {p["Name"]:p for p in install["MountCandidates"]}
    profile = {}
    for name in ("StationaryFrame","MotorPlate","YawFoot"):
        pose = np.array(parts[name]["Transform"])
        file = parts[name]["File"].rsplit("/",1)[-1][3:-7]+".stl"
        mesh = read_mesh(GEOMETRY/"j2"/file)
        profile[name] = section(mesh@pose[:9].reshape(3,3)+pose[9:12])

    fig, panels = plt.subplots(1,2,figsize=(10.9,4.3),sharex=True,sharey=True)
    palette = {"StationaryFrame":("#bf512c","J2 支架"),
               "MotorPlate":("#7a5890","J2 电机板"),"YawFoot":("#57825b","J2 安装底脚")}
    names = [("J1_J2MountDisk","原转盘"),("J1_J2RelievedMountDisk","两级避让转盘")]
    for panel,(name,title) in zip(panels,names):
        rotor = section(read_mesh(GEOMETRY/(name+".stl"))+np.array(install["YawOrigin"]))
        panel.add_collection(LineCollection(rotor,colors="#1b5378",linewidths=2.5,label="J1 转盘"))
        for part,contours in profile.items():
            color,label=palette[part]
            panel.add_collection(LineCollection(contours,colors=color,linewidths=1.7,label=label))
        panel.set(xlim=(-49,47),ylim=(39,87),aspect="equal",title=title,xlabel="整机 Y（mm）")
        panel.grid(linestyle=":",alpha=.35)
        panel.set_axisbelow(True)
    panels[0].set_ylabel("整机 Z（mm）")
    panels[0].annotate("实体重叠",xy=(-20,59),xytext=(0,54),color="#92350d",
                       arrowprops=dict(arrowstyle="->",color="#92350d"))
    panels[1].annotate("转盘背面避让",xy=(-26,48.8),xytext=(-12,54),color="#1b5378",
                       arrowprops=dict(arrowstyle="->",color="#1b5378"))
    handles, labels = panels[1].get_legend_handles_labels()
    fig.legend(handles,labels,loc="lower center",ncol=4,frameon=False)
    fig.subplots_adjust(left=.08,right=.97,bottom=.24,top=.91,wspace=.12)
    fig.savefig(ROOT/"output"/"j2-strength"/"j1-j2-rotor-section.png",dpi=164)
    plt.close(fig)


if __name__ == "__main__":
    main()
