"""Write a nominal beam calculation and an axial layout chart."""

import json
import math
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties, fontManager
from matplotlib.patches import Rectangle


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "output"
NSK = "https://www.nsk.com/engineering/products/bearings/ball-bearings/deep-groove-ball-bearings/extra-small-ball-bearings-and-miniature-ball-bearings-metric-series/688add-esm-md.html"


def load_screen(layout):
    old = ROOT.parent/"SixAxisArm-Integrated"/"output"/"j2-strength"/"j2_strength_and_drive.json"
    drive = json.loads(old.read_text(encoding="utf-8-sig"))["Drive"]
    force = drive["MinimumRadialLoadAtPulleyN"]
    torque = drive["GearheadDesignPeakOutputNm"]
    span = (layout["FrontBearingCenterMm"]-layout["RearBearingCenterMm"])/1000
    arm = (layout["BeltPlaneMm"]-layout["FrontBearingCenterMm"])/1000
    front = force*(1+arm/span)
    rear = force*arm/span
    diameter = .008
    bending = force*arm
    sigma = 32*bending/(math.pi*diameter**3)
    shear = 16*torque/(math.pi*diameter**3)
    area_moment = math.pi*diameter**4/64
    deflection = force*arm**2*(arm+span)/(3*205e9*area_moment)
    report = dict(DesignPulleyRadialN=force, DesignInputTorqueNm=torque,
        BearingCenterSpanMm=span*1000, PulleyCantileverMm=arm*1000,
        NearBearingRadialN=front, FarBearingRadialN=rear,
        NSK688ADDStaticRadialRatingN=710, NearBearingStaticRatingRatio=710/front,
        ShaftNominalCombinedStressMpa=math.hypot(sigma,math.sqrt(3)*shear)/1e6,
        ShaftElasticPulleyDeflectionMm=1000*deflection, BearingSource=NSK,
        ModelScope="Rigid bearing supports and a uniform 8 mm steel beam, E = 205 GPa. "
                   "Nominal static forces only; no shoulder or keyway stress concentration, "
                   "housing flexibility, fits, preload, coupling loads, or bearing life.")
    (OUTPUT/"input_support_load_screen.json").write_text(json.dumps(report,indent=2)+"\n",encoding="utf-8")


def drawing(layout):
    font_name = "DejaVu Sans"
    for fp in (Path("C:/Windows/Fonts/msyh.ttc"), Path("/System/Library/Fonts/PingFang.ttc"), Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")):
        if fp.exists():
            fontManager.addfont(str(fp))
            font_name = FontProperties(fname=str(fp)).get_name()
            break
    plt.rcParams.update({"font.family":font_name,"axes.unicode_minus":False})
    fig, ax = plt.subplots(figsize=(11.1,4.9))
    center = layout["BeltPlaneMm"]
    parts = {p["Name"]:p["Shapes"] for p in layout["Parts"]}
    entries = {p["Name"]:p for p in layout["Instances"]}

    def axial(z):
        return center-z

    def band(z1,z2,r1,r2,color,layer=2):
        start,end = sorted((axial(z1),axial(z2)))
        for bottom in (r1,-r2):
            ax.add_patch(Rectangle((start,bottom),end-start,r2-r1,facecolor=color,
                                  edgecolor="#f7f8fa",linewidth=.9,zorder=layer))

    def round_shape(p, placement=0., color="#4c6073", layer=2):
        radius,width,*bore = [1000*value for value in p["Size"]]
        middle = p["Center"][2]*1000+placement
        band(middle-width/2,middle+width/2,bore[0] if bore else 0,radius,color,layer)

    # Bearing holder section and the fixed plate it sits against.
    band(-70,-66,11.8,23.5,"#cbd1d7")
    band(-75,-70,8.025,21.5,"#576e86")
    for seat in parts["InputCarrier"][1:3]:
        round_shape(seat,color="#576e86",layer=3)
    for item in ("FrontInputBearing","RearInputBearing"):
        round_shape(parts["Bearing688Envelope"][0],1000*entries[item]["Position"][2],"#79aa78",4)
    for item in ("FrontInputRing","RearInputRing"):
        z = 1000*entries[item]["Position"][2]
        band(z-.36,z+.36,7.05,8.36,"#af7e43",5)
    for stage in parts["IndependentInputShaft"][:3]:
        round_shape(stage,color="#a4acb4",layer=5)
    for pin in ("PulleySpacer","CouplerSpacer","AxialWasher"):
        round_shape(parts[pin][0],color="#8095a6",layer=5)
    for detail in parts["KeyedDriver15T"][1:4]:
        round_shape(detail,color="#e58237",layer=4)
    band(center-4.5,center+4.5,4.04,7.15,"#e58237",4)
    round_shape(parts["OldhamDrivenHub"][0],color="#57728d",layer=4)
    round_shape(parts["OldhamCrossDisk"][0],color="#409f9d",layer=4)
    round_shape(parts["OldhamDrivingHub"][0],color="#57728d",layer=4)
    for stage in parts["ReducerOutputGauge"]:
        round_shape(stage,color="#b39a78",layer=5)
    ax.axhline(0,color="#485967",linewidth=.8,linestyle=(0,(5,5)),zorder=6)

    def label(text,point,where):
        ax.annotate(text,point,xytext=where,ha="center",fontsize=10.4,color="#1d3248",
                    arrowprops=dict(arrowstyle="-",color="#637c91",linewidth=1),
                    bbox=dict(facecolor="white",edgecolor="none",pad=1.7),zorder=7)

    near,far = axial(layout["FrontBearingCenterMm"]),axial(layout["RearBearingCenterMm"])
    label("15 齿主动轮",(-2,7),(0,22))
    label("原电机板",(11.3,21),(8,-26))
    label("独立轴承座",(22,9.3),(23,17))
    label("Ø8 mm 轴颈",(13,2.8),(23.5,-16.5))
    label("三件式十字滑块联轴器",(49,8),(49,22))
    label("减速机 Ø8 mm 接口基准",(69,4.7),(68,-17))
    ax.annotate("",(near,-23),(far,-23),arrowprops=dict(arrowstyle="<->",color="#507055"))
    ax.text((near+far)/2,-25.5,f"轴承中心距 {far-near:g} mm",ha="center",color="#365740",fontsize=9.5)
    ax.text(38,-26,"绿色为两只 688 轴承",color="#365740",fontsize=9.5)
    ax.set(xlim=(-12,79),ylim=(-30,27),xlabel="以带平面为零点，朝减速机方向的轴向距离（mm）",
           yticks=[],title="J2 主动轮独立支撑轴向布置")
    for edge in ("left","right","top"):
        ax.spines[edge].set_visible(False)
    ax.grid(axis="x",linestyle=":",alpha=.25)
    ax.set_axisbelow(True)
    fig.tight_layout()
    fig.savefig(OUTPUT/"input-support-section.png",dpi=168)
    plt.close(fig)


if __name__ == "__main__":
    dimensions = json.loads((ROOT/"source"/"support_layout.json").read_text(encoding="utf-8-sig"))
    load_screen(dimensions)
    drawing(dimensions)
