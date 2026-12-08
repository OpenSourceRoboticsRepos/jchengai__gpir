#!/usr/bin/env python3
"""Parse [GPIR_TIMING]/[GPIR_CYCLE] lines of the planning node plus the driver JSON; print per-step
statistics in the layout of Table I of the paper (min/avg/max ms)."""
import json, re, sys
log, drv, mode = sys.argv[1], sys.argv[2], sys.argv[3]
rx = re.compile(r"\[GPIR_TIMING\] cand=(\d+) mode=(\S+) sdf=([\d.]+) path=([\d.]+) st=([\d.]+) refine=([\d.]+) iters=(\d+) total=([\d.]+)")
rc = re.compile(r"\[GPIR_CYCLE\] candidates=(\d+) plan_once=([\d.]+)")
rows, cyc, fails, aborts = [], [], 0, 0
for line in open(log, errors="replace"):
    m = rx.search(line)
    if m:
        rows.append(dict(cand=int(m[1]), sdf=float(m[3]), path=float(m[4]), st=float(m[5]),
                         refine=float(m[6]), iters=int(m[7]), total=float(m[8])))
    m = rc.search(line)
    if m:
        cyc.append(float(m[2]))
    if "[Plan]: cannot find valid trajectory" in line:
        fails += 1
    if "[GPIR_EXCEPTION]" in line or "terminate called" in line:
        aborts += 1
d = json.load(open(drv))
main = [r for r in rows if r["cand"] == 0]
def s(v): return (min(v), sum(v) / len(v), max(v)) if v else (float("nan"),) * 3
ref = [r["refine"] for r in main if r["iters"] > 0]
res = {"mode": mode, "planned_cycles": len(cyc), "main_candidate_plans": len(main),
       "refinement_cycles": len(ref), "failed_cycles": fails, "planner_aborts": aborts,
       "path_ms": s([r["path"] + r["sdf"] for r in main]), "speed_ms": s([r["st"] for r in main]),
       "refine_ms": s(ref), "total_ms": s([r["total"] for r in main]), "plan_once_ms": s(cyc),
       "frac_cycles_below_50ms": (sum(1 for c in cyc if c < 50.0) / len(cyc)) if cyc else 0.0}
res.update(d)
f = lambda t: "%.2f/%.2f/%.2f" % t
print("[demo] mode=%s cycles=%d (refined %d, failed %d, gtsam exceptions %d) | ms min/avg/max: path %s | speed %s | refine %s | total(main cand) %s | PlanOnce %s | <50ms %.1f%%"
      % (mode, len(cyc), len(ref), fails, aborts, f(res["path_ms"]), f(res["speed_ms"]), f(res["refine_ms"]),
         f(res["total_ms"]), f(res["plan_once_ms"]), 100 * res["frac_cycles_below_50ms"]))
print("[demo] mode=%s drive: sim %.0f s (wall %.0f s), %.0f m, mean %.1f m/s, obstacles added %d, collisions %d"
      % (mode, d["sim_seconds"], d["wall_seconds"], d["distance_m"], d["mean_speed_mps"], d["obstacles_added"], d["collisions"]))
json.dump(res, open(drv.replace(".json", "_summary.json"), "w"))
ok = len(cyc) >= 100 and d["distance_m"] > 100
sys.exit(0 if ok else 1)
