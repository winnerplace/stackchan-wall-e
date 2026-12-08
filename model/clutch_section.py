import math
import runpy
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon

out = sys.argv[1]
sys.argv = ["crown.py", "--strider", ".", "--out", "/tmp/unused"]
c = runpy.run_path(str(Path(__file__).with_name("crown.py")), run_name="section")
d = c["d"]
plt.rcParams["font.family"] = "AppleGothic"

p2 = c["spur_phases"]()[1]
deck = c["deck"]()
spur = c["spur_dog"](p2)
ring = c["clutch_ring"]()
fork = c["fork_bar"]()
shaft = c["hex_shaft"](c["SHAFT_X0"], c["TRACK_X0"], True, False, in_clear=c["SHAFT_X0"] - c["BRAKE_X0"] + 0.15).translate((0, c["REAR_Y"], c["AXLE_Z"]))
Z0, Z1 = c["AXLE_Z"] - 9.5, c["AXLE_Z"] + 9.5
window = d.box(15.5, 41.0, -60, 10, Z0, Z1)
to_xz = d.mat([[1, 0, 0, 0], [0, 0, 1, 0], [0, 1, 0, 0]])
y_cut = c["REAR_Y"]
colors = dict(deck="#2d3340", spur="#e53a2f", ring="#f08a3c", fork="#5b6270", shaft="#b9bcc0")
titles = {-6.0: "머리 피치 2도, 오른쪽 구동, 왼쪽 브레이크", 0.0: "머리 피치 8도, 양쪽 구동(직진)", 6.0: "머리 피치 14도, 오른쪽 브레이크, 왼쪽 구동"}
names = dict(deck="데크(브레이크 블록, 받침벽)", shaft="뒤 바퀴 육각축", ring="클러치 링", spur="도그 스퍼 16T", fork="포크 바")

fig, axes = plt.subplots(3, 1, figsize=(7.2, 7.8))
for ax, deg in zip(axes, (-6.0, 0.0, 6.0)):
    shift = c["bar_shift"](math.radians(deg))
    shapes = [("deck", deck), ("shaft", shaft), ("spur", spur), ("ring", ring.translate((shift, 0, 0))), ("fork", fork.translate((shift, 0, 0)))]
    for key, shape in shapes:
        section = d.apply(shape ^ window, to_xz).slice(y_cut)
        for poly in section.to_polygons():
            ax.add_patch(Polygon(poly, closed=True, facecolor=colors[key], edgecolor="black", linewidth=0.4))
    ax.set_xlim(15.5, 41.0)
    ax.set_ylim(Z0, Z1)
    ax.set_aspect("equal")
    ax.set_title(f"{titles[deg]} (링 이동 {shift + 0.0:+.1f} mm)", fontsize=10)
    ax.set_xticks([])
    ax.set_yticks([])
handles = [Polygon([[0, 0]], facecolor=colors[k], edgecolor="black", linewidth=0.4, label=names[k]) for k in ("deck", "shaft", "ring", "spur", "fork")]
fig.legend(handles=handles, loc="lower center", ncol=5, fontsize=8, frameon=False, bbox_to_anchor=(0.5, 0.035))
fig.text(0.5, 0.01, "오른쪽 뒤 바퀴축 중심을 지나는 세로 단면입니다. 왼쪽이 로봇 가운데, 오른쪽이 바깥쪽이고 위가 하늘 방향입니다.\n위쪽 절반에 스퍼의 도그와 블록의 브레이크 이가, 아래쪽 절반에 링의 이가 보입니다. 아래쪽 회색 막대는 링 홈을 감싼 포크 바 갈퀴입니다.", ha="center", fontsize=8, linespacing=1.5)
fig.tight_layout(rect=(0, 0.08, 1, 1))
fig.savefig(out, dpi=160)
print("wrote", out)
