#!/usr/bin/env python3
"""Fallback: summarize the user's already-recorded distributed trial, without re-running."""
import math
import re
import statistics
from pathlib import Path
base=Path.home()/"drone_formation"/"results"
pattern=re.compile(r"Step:\s*(\d+)\s*\|\s*Drone:\s*\w+\s*\|\s*Error:\s*([\d.eE+-]+)\s*m\s*\|\s*Leader Vx:\s*([\d.eE+-]+)")
out=["EXISTING DISTRIBUTED MOVING TRIAL 1", "Motion window: 0.4 <= measured Leader Vx <= 0.6 m/s within the previously identified step ranges."]
for role,lo,hi in [("follower1",545,739),("follower2",384,578)]:
    file=base/f"distributed_{role}_moving_trial1.txt"
    if not file.is_file():
        out.append(f"{role}: missing {file.name}")
        continue
    records=[]
    for line in file.read_text().splitlines():
        m=pattern.search(line)
        if m:
            step,error,vx=int(m[1]),float(m[2]),float(m[3])
            if lo<=step<=hi and 0.4<=vx<=0.6: records.append((error,vx))
    if not records:
        out.append(f"{role}: no selected samples")
        continue
    errs=[r[0] for r in records]; speeds=[r[1] for r in records]
    out.extend([f"{role} | samples: {len(errs)}",
                f"  Mean error: {statistics.mean(errs):.4f} m",
                f"  RMSE: {math.sqrt(statistics.mean(e*e for e in errs)):.4f} m",
                f"  Maximum error: {max(errs):.4f} m",
                f"  Mean leader Vx: {statistics.mean(speeds):.4f} m/s",
                f"  Mean Vx bias from 0.5 m/s: {statistics.mean(speeds)-0.5:+.4f} m/s"])
output="\n".join(out)+"\n"
print(output)
if base.is_dir():
    target=base/"distributed_performance_final_summary.txt"
    target.write_text(output)
    print(f"Saved: {target}")
