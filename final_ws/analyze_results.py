#!/usr/bin/env python3
"""Produce real metrics and an SVG chart directly from this run's CSV files."""
import csv
import math
import statistics
import sys
from pathlib import Path
from html import escape

folder = Path(sys.argv[1])
def read(name):
    with (folder / (name + ".csv")).open() as f:
        out = []
        for row in csv.DictReader(f):
            out.append({k: (v if k == "phase" else float(v)) for k, v in row.items()})
        return out
try:
    leader, f1, f2 = (read(n) for n in ("leader", "follower1", "follower2"))
except (OSError, ValueError, TypeError) as error:
    sys.exit(f"Cannot analyze: {error}")
if min(len(leader), len(f1), len(f2)) < 10:
    sys.exit("Incomplete run: too few logged samples.")
moving_start = next((r["wall_s"] for r in leader if r["elapsed_s"] >= 7.5), None)
moving_end = next((r["wall_s"] for r in leader if r["elapsed_s"] >= 25.0), None)
final_start = next((r["wall_s"] for r in leader if r["elapsed_s"] >= 30.0), None)
if None in (moving_start, moving_end, final_start):
    sys.exit("Incomplete leader trajectory; a full 34-second run is required.")
displacement = leader[-1]["x"] - leader[0]["x"]
passed = abs(displacement - 10.0) <= 0.25
lines = [
    "DISTRIBUTED FORMATION - GAZEBO KINEMATIC SIMULATION",
    f"Leader measured X displacement: {displacement:.3f} m (target 10.000 m)",
    "Moving metrics: common leader elapsed window 7.5 to 25.0 s.",
    "Final metrics: common leader elapsed window 30.0 to end of run.",
    "Illustrative demo targets: moving RMSE <= 0.40 m; final mean <= 0.10 m;",
    "leader displacement within 0.25 m; at least 99% service acknowledgements.",
    "These are demonstration criteria, not flight safety requirements.",
    ""
]
leader_rate = statistics.mean(r["accepted"] for r in leader)
lines.append(f"Leader commands acknowledged: {leader_rate*100:.1f}%")
passed &= leader_rate >= 0.99
for name, rows in [("Follower 1", f1), ("Follower 2", f2)]:
    moving = [r["error_m"] for r in rows if moving_start <= r["wall_s"] <= moving_end]
    final = [r["error_m"] for r in rows if r["wall_s"] >= final_start and r["wall_s"] <= leader[-1]["wall_s"]]
    rate = statistics.mean(r["accepted"] for r in rows)
    # Require enough received samples rather than passing an interrupted run.
    if len(moving)<50 or len(final)<15:
        lines.append(f"{name}: INCOMPLETE; {len(moving)} moving and {len(final)} final samples.")
        passed = False
        continue
    rmse = math.sqrt(statistics.mean(x*x for x in moving))
    final_mean = statistics.mean(final)
    ok = rmse <= 0.4 and final_mean <= 0.1 and rate >= 0.99
    passed &= ok
    lines += [
        f"{name}:",
        f"  Moving samples: {len(moving)}",
        f"  Moving mean: {statistics.mean(moving):.4f} m",
        f"  Moving RMSE: {rmse:.4f} m",
        f"  Moving maximum: {max(moving):.4f} m",
        f"  Final samples: {len(final)}",
        f"  Final mean: {final_mean:.4f} m",
        f"  Final maximum: {max(final):.4f} m",
        f"  Commands acknowledged: {rate*100:.1f}%",
        f"  Demo target: {'PASS' if ok else 'NOT MET'}",
        ""
    ]
lines += [f"Overall demo criteria: {'PASS' if passed else 'NOT MET'}",
          "Scope: position-level high-level simulation, not rotor/thrust control or RTL co-simulation."]
summary = "\n".join(lines)+"\n"
(folder / "performance_summary.txt").write_text(summary)
print(summary)

# Dependency-free SVG: all values drawn from logged measurements.
W,H=1100,760
svg=[f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">',
     '<rect width="1100" height="760" fill="#f9fafb"/>',
     '<g font-family="Arial, sans-serif" fill="#172033">',
     '<text x="42" y="44" font-size="27" font-weight="bold">Distributed formation — measured simulation results</text>']
colors=["#2563eb","#16965a","#d97706"]
def label(x,y,t,size=13,anchor="start"):
    svg.append(f'<text x="{x}" y="{y}" font-size="{size}" text-anchor="{anchor}">{escape(str(t))}</text>')
def panel(x,y,w,h,title,xlabel,ylabel,xmin,xmax,ymin,ymax,series):
    # Same scale for XY trajectory by panel geometry and explicit axis bounds.
    label(x,y-14,title,18)
    def px(v): return x+(v-xmin)/(xmax-xmin)*w
    def py(v): return y+h-(v-ymin)/(ymax-ymin)*h
    for i in range(6):
        a=xmin+(xmax-xmin)*i/5; b=ymin+(ymax-ymin)*i/5
        xx=px(a); yy=py(b)
        svg.append(f'<path d="M {xx:.1f} {y} V {y+h} M {x} {yy:.1f} H {x+w}" fill="none" stroke="#dbe2ea" stroke-width="1"/>')
        label(xx,y+h+18,f"{a:.1f}",11,"middle"); label(x-8,yy+4,f"{b:.1f}",11,"end")
    svg.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" fill="none" stroke="#526174"/>')
    label(x+w/2,y+h+41,xlabel,13,"middle")
    svg.append(f'<text x="{x-55}" y="{y+h/2}" font-size="13" text-anchor="middle" transform="rotate(-90 {x-55} {y+h/2})">{escape(ylabel)}</text>')
    for pts,color in series:
        points=" ".join(f"{px(a):.2f},{py(b):.2f}" for a,b in pts)
        svg.append(f'<polyline points="{points}" fill="none" stroke="{color}" stroke-width="2.5"/>')
        if pts:
            for a,b in (pts[0],pts[-1]):
                svg.append(f'<circle cx="{px(a):.2f}" cy="{py(b):.2f}" r="4" fill="{color}"/>')
allrows=leader+f1+f2
xmin=min(r["x"] for r in allrows)-0.5; xmax=max(r["x"] for r in allrows)+0.5
# 920x250 panel; choose Y extent to preserve a common meters-per-pixel ratio.
ycenter=(max(r["y"] for r in allrows)+min(r["y"] for r in allrows))/2
yhalf=max((xmax-xmin)*250/920/2, (max(r["y"] for r in allrows)-min(r["y"] for r in allrows))/2+0.5)
# Use x bounds matching panel aspect ratio when vertical extent is larger.
xcenter=(xmin+xmax)/2; xhalf=yhalf*920/250
panel(100,100,920,250,"XY trajectories (start/end marked)","X (m)","Y (m)",xcenter-xhalf,xcenter+xhalf,ycenter-yhalf,ycenter+yhalf,
      [([(r["x"],r["y"]) for r in rows],color) for rows,color in zip((leader,f1,f2),colors)])
t0=leader[0]["wall_s"]; tmax=max(r["wall_s"]-t0 for r in allrows)
tmin=min(r["wall_s"]-t0 for r in allrows)
emax=max(0.5,max(r["error_m"] for r in f1+f2)*1.05)
panel(100,470,920,210,"Follower formation error","Time since leader started (s)","Error (m)",min(0,tmin),max(1,tmax),0,emax,
      [([(r["wall_s"]-t0,r["error_m"]) for r in rows],color) for rows,color in zip((f1,f2),colors[1:])])
for i,(name,color) in enumerate(zip(("Leader","Follower 1","Follower 2"),colors)):
    x=640+i*125
    svg.append(f'<path d="M{x} 75 h20" stroke="{color}" stroke-width="4"/>'); label(x+25,79,name,12)
svg.append('</g></svg>')
(folder / "formation_results.svg").write_text("\n".join(svg))
print(f"Results saved in {folder}")
sys.exit(0 if passed else 2)
