"""Draw the two primary J2 dimension views directly from the layout."""

import html
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LAYOUT = json.loads((ROOT/"source"/"j2-layout.json").read_text(encoding="utf-8"))
STATS = LAYOUT["Stats"]
PARTS = {part["Name"]:part for part in LAYOUT["Parts"]}
ROWS = ['<svg xmlns="http://www.w3.org/2000/svg" width="1280" height="770" viewBox="0 0 1280 770">',
        '<defs><marker id="arrow" markerWidth="8" markerHeight="8" refX="4" refY="4" orient="auto-start-reverse"><path d="M0 0 L8 4 L0 8 Z" fill="#155e75"/></marker></defs>',
        '<rect width="1280" height="770" fill="#f5f8fa"/>']


def text(x,y,label,size=18,color="#1d303c",weight=400):
    ROWS.append(f'<text x="{x}" y="{y}" font-size="{size}" font-weight="{weight}" fill="{color}" '
                f'font-family="Microsoft YaHei,Segoe UI,sans-serif">{html.escape(label)}</text>')


def line(x1,y1,x2,y2,color="#58707e",arrow=False,dash=False):
    m=' marker-start="url(#arrow)" marker-end="url(#arrow)"' if arrow else ""
    d=' stroke-dasharray="5 5"' if dash else ""
    ROWS.append(f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" stroke="{color}" stroke-width="1.5"{m}{d}/>')


def box(x,y,w,h,fill,stroke="#9bb0bc",r=0):
    ROWS.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{r}" fill="{fill}" stroke="{stroke}"/>')


def circle(x,y,r,fill,stroke="#344a58",dash=False):
    d=' stroke-dasharray="4 4"' if dash else ""
    ROWS.append(f'<circle cx="{x}" cy="{y}" r="{r}" fill="{fill}" stroke="{stroke}" stroke-width="1.2"{d}/>')


def outline(loops, x0, y0,s, yoff=0,fill="#334c59"):
    data = []
    for loop in loops:
        positions = [(x0 + 1000*s*p[0], y0+s*(1000*p[1]+yoff)) for p in loop]
        data.append("M"+" L".join(f"{x:.3f} {y:.3f}" for x,y in positions)+" Z")
    ROWS.append(f'<path d="{" ".join(data)}" fill="{fill}" fill-rule="evenodd" stroke="#304b5a" stroke-width="1.4"/>')


text(44,61,"J2 肩关节传动与轴系",34,weight=700)
text(44,93,"名义尺寸 · mm     模块 Z 轴沿肩关节输出轴",16,"#4f6573")
box(40,122,538,582,"white","#d4e0e6",16)
box(600,122,640,582,"white","#d4e0e6",16)

text(65,166,"同步带侧",23,weight=700)
x0,y0,s=296,325,4.05
C=STATS["CenterDistanceMm"]
outline(PARTS["TimingBelt"]["Shapes"][0]["Contours"],x0,y0,s,fill="#2e4350")
outline(PARTS["DrivenPulley"]["Shapes"][0]["Contours"],x0,y0,s,fill="#e6eef2")
outline(PARTS["DriverPulley"]["Shapes"][0]["Contours"],x0,y0,s,yoff=C,fill="#c0d0d8")
circle(x0,y0,5.04*s,"#445d6a")
circle(x0,y0+C*s,4.04*s,"#445d6a")
line(x0-125,y0,x0+155,y0,dash=True)
line(x0-75,y0+C*s,x0+155,y0+C*s,dash=True)
line(476,y0,476,y0+C*s,"#155e75",arrow=True)
text(430,y0+C*s/2-12,f"{C:.3f}",17,"#155e75",700)
text(130,241,"60 齿从动轮",18,weight=700)
text(156,587,"15 齿主动轮",18,weight=700)
text(82,641,"3 mm 齿距 · 222 mm 节线长度 · 4∶1 带级",17,"#155e75",700)

text(625,166,"输出轴纵剖示意",23,weight=700)
axis_x,axis_y=1120,375


def projection(axial):
    return axis_x+axial*5.62


def rim(z0,z1,inside,outside,color):
    span = projection(z1)-projection(z0)
    for direction in (-1,1):
        y = axis_y - outside*4.3 if direction<0 else axis_y + inside*4.3
        box(projection(z0),y,span,(outside-inside)*4.3,color)


rim(-43,-6.1,16,24,"#eb984f")
rim(-32,-17,14.4,16,"#eb984f")
for center in (-36.5,-12.5):
    rim(center-4.5,center+4.5,12.35,16,"#7a9caa")
    rim(center-4.5,center+4.5,7.5,10.6,"#7a9caa")
rim(-70,-41,0,5,"#566c7b")
rim(-41,-5.5,0,7.5,"#566c7b")
rim(-5.5,0,0,27,"#566c7b")
rim(0,2,0,12,"#566c7b")
rim(-60,-51,5.1,28.5,"#9aafbd")
rim(-71.5,-70,0,3,"#5f95a6")
rim(-75,-73.6,0,12,"#48946f")
line(675,axis_y,1190,axis_y,dash=True)
for center in (-36.5,-12.5):
    line(projection(center),272,projection(center),235,dash=True)
line(projection(-36.5),242,projection(-12.5),242,"#155e75",arrow=True)
text(projection(-32.8),227,"24 mm 轴承跨距",17,"#155e75",700)
text(666,530,"输出编码器",16,weight=700)
line(724,499,projection(-73.6),axis_y+49)
text(842,530,"双 6002 轴承",16,weight=700)
line(896,508,projection(-31),axis_y+70)
text(1070,530,"上臂接合面",16,weight=700)
line(1149,509,projection(0),axis_y+112)
text(641,641,"Ø15 主轴颈 · Ø10 带轮轴颈 · Ø24 输出止口",17,"#155e75",700)
text(45,741,"两视图独立比例。剖视为接口和支撑示意，装配细节见 SolidWorks 原生总成。",15,"#58707e")
ROWS.append("</svg>")
(ROOT/"output"/"J2结构尺寸示意.svg").write_text("\n".join(ROWS),encoding="utf-8")
