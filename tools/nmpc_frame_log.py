"""Read the NMPC frame log of the firmware (NMPC_CMD v13/v14, key *) from a PuTTY log and summarise it.

The firmware prints one CSV block per * between "LOG begin" and "LOG end" (README firmware, v13).
  python tools/nmpc_frame_log.py putty.log              summary of the last block in the file
  python tools/nmpc_frame_log.py putty.log --all        summary of every block (A/B runs one after another)
  python tools/nmpc_frame_log.py putty.log --csv out.csv  the last block with columns in degrees and CNT
Per motor it reports the command speed, its change per frame, |command - reference|, the encoder following
error and the driver lag tau fitted to following = -tau * STEP rate (a first-order closed-loop driver).
Python 3.9+, standard library only.
"""
import argparse
import csv
import math
import re
import sys
from pathlib import Path

COLUMNS = ["k", "solve_us", "update_us", "kind", "flags", "cand", "evals",
           "step1", "step2", "step3", "down1", "down2", "down3",
           "cmd1", "cmd2", "cmd3", "ref1", "ref2", "ref3"]
KINDS = ["tracking", "reduced", "braking", "replay", "clamp"]
SOURCES = ["solver", "replay", "clamp"]


def read_blocks(path):
    """Every LOG begin ... LOG end block: (title, meta dict, rows as int lists, problems)."""
    blocks, block = [], None
    for raw in Path(path).read_text(encoding="utf-8", errors="replace").splitlines():
        line = raw.strip()
        if line.startswith("LOG begin"):
            block = {"title": line[len("LOG begin"):].strip(), "meta": {}, "rows": [], "problems": []}
            continue
        if block is None:
            continue
        if line.startswith("LOG meta"):
            block["meta"] = dict(re.findall(r"(\w+)=([^\s]+)", line))
        elif line == "LOG end" or line.startswith("LOG aborted"):
            if line != "LOG end":
                block["problems"].append(line)
            blocks.append(block)
            block = None
        elif line and line[0].isdigit():
            fields = line.split(",")
            if len(fields) == len(COLUMNS) and all(re.fullmatch(r"-?\d+", f) for f in fields):
                block["rows"].append([int(f) for f in fields])
            else:
                block["problems"].append(f"bad line: {line[:60]}")
    if block is not None:
        block["problems"].append("no LOG end (log cut off?)")
        blocks.append(block)
    return blocks


def number(meta, key, default=0.0):
    try:
        return float(meta[key])
    except (KeyError, ValueError):
        return default


def analyse(block):
    meta, rows = block["meta"], block["rows"]
    step_deg = number(meta, "step_udeg", 22500) * 1e-6
    cnt_per_step = number(meta, "cnt_num", 5) / number(meta, "cnt_den", 2)
    dt = number(meta, "dt_ms", 10) * 1e-3
    cap = number(meta, "cap_cdeg_s") / 100
    limit = number(meta, "limit_cdeg_s") / 100
    torque_cap = number(meta, "torque_cap_cNm") / 100      # v14; absent (0) in v13 logs
    col = {name: i for i, name in enumerate(COLUMNS)}
    n = len(rows)
    out = {"frames": n, "cap": cap, "limit": limit, "torque_cap": torque_cap, "motors": []}
    if not n:
        return out
    for name in ("solve_us", "update_us"):
        values = [r[col[name]] for r in rows]
        out[name] = (sum(values) / n, max(values))
    out["kinds"] = {KINDS[k] if k < len(KINDS) else str(k): sum(r[col["kind"]] == k for r in rows)
                    for k in sorted({r[col["kind"]] for r in rows})}
    out["held"] = sum(r[col["flags"]] & 1 for r in rows)
    out["budget_stops"] = sum((r[col["flags"]] >> 1) & 1 for r in rows)
    out["torque_scaled"] = sum((r[col["flags"]] >> 2) & 1 for r in rows)
    for m in range(3):
        cmd = [r[col[f"cmd{m+1}"]] / 8 * step_deg for r in rows]      # deg from the start
        ref = [r[col[f"ref{m+1}"]] / 8 * step_deg for r in rows]
        steps = [r[col[f"step{m+1}"]] for r in rows]
        down = [r[col[f"down{m+1}"]] for r in rows]
        speed = [(cmd[k] - (cmd[k-1] if k else 0.0)) / dt for k in range(n)]   # mean over each frame, deg/s
        change = [abs(speed[k] - (speed[k-1] if k else 0.0)) for k in range(n)]
        follow = [down[k] - cnt_per_step * steps[k] for k in range(n)]        # CNT, < 0 = arm behind (down move)
        # STEP rate at the sample (CNT/s), central difference of the STEP completed at the samples.
        rate = [cnt_per_step * (steps[min(k+1, n-1)] - steps[max(k-1, 0)]) / ((min(k+1, n-1) - max(k-1, 0)) * dt)
                if n > 1 else 0.0 for k in range(n)]
        moving = [k for k in range(n) if abs(rate[k]) > 100]   # > 0.9 deg/s
        sxx = sum(rate[k] ** 2 for k in moving)
        sxy = sum(rate[k] * follow[k] for k in moving)
        tau = -sxy / sxx if sxx else math.nan
        residual = [follow[k] + tau * rate[k] for k in moving] if sxx else []
        out["motors"].append({
            "max_speed": max(abs(v) for v in speed),
            "above_cap": sum(abs(v) > cap + 0.05 for v in speed) if cap > 0 else 0,
            "max_change": max(change),
            "max_lag_ref": max(abs(c - r) for c, r in zip(cmd, ref)),
            "max_follow": max(abs(f) for f in follow),
            "tau_ms": tau * 1e3,
            "tau_frames": len(moving),
            "residual_rms": math.sqrt(sum(e * e for e in residual) / len(residual)) if residual else math.nan,
        })
    return out


def report(block, index):
    meta = block["meta"]
    a = analyse(block)
    print(f"Block {index}: {block['title']}")
    for p in block["problems"]:
        print(f"  WARNING: {p}")
    logged = int(number(meta, "logged", -1))
    if logged >= 0 and logged != a["frames"]:
        print(f"  WARNING: {a['frames']} data lines, the firmware logged {logged}")
    if meta.get("truncated") == "1":
        print("  NOTE: the run was longer than the log (first 3000 frames only)")
    if not a["frames"]:
        return a
    source = SOURCES[int(number(meta, "source"))] if int(number(meta, "source")) < 3 else meta.get("source")
    print(f"  source {source}, speed limit {a['limit']:.1f} deg/s" + (f" (cap {a['cap']:.0f})" if a["cap"] else "")
          + f", {a['frames']} frames, kinds {a['kinds']}, held {a['held']}, budget stops {a['budget_stops']}")
    if a["torque_cap"]:
        print(f"  torque cap {a['torque_cap']:.2f} N*m (model, solver only): {a['torque_scaled']} frames scaled by it")
    print(f"  solve mean/max {a['solve_us'][0]:.0f}/{a['solve_us'][1]} us, sample to update "
          f"{a['update_us'][0]:.0f}/{a['update_us'][1]} us")
    for m, s in enumerate(a["motors"]):
        cap = f", frames above the cap {s['above_cap']}" if a["cap"] else ""
        print(f"  M{m+1}: speed max {s['max_speed']:.1f} deg/s{cap}, change max {s['max_change']:.1f} deg/s per frame,"
              f" |cmd-ref| max {s['max_lag_ref']:.3f} deg, following max {s['max_follow']:.1f} CNT,"
              f" lag tau {s['tau_ms']:.1f} ms (fit on {s['tau_frames']} frames, rms {s['residual_rms']:.1f} CNT)")
    return a


def write_csv(block, target):
    meta, rows = block["meta"], block["rows"]
    step_deg = number(meta, "step_udeg", 22500) * 1e-6
    cnt_per_step = number(meta, "cnt_num", 5) / number(meta, "cnt_den", 2)
    dt = number(meta, "dt_ms", 10) * 1e-3
    start = [float(v) / 100 for v in meta.get("start_cdeg", "0,0,0").split(",")]
    col = {name: i for i, name in enumerate(COLUMNS)}
    with open(target, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "solve_us", "update_us", "kind", "flags"]
                   + [f"{name}{m}" for name in ("cmd_deg", "ref_deg", "issued_cnt", "encoder_cnt", "following_cnt")
                      for m in (1, 2, 3)])
        for r in rows:
            values = [r[col["k"]] * dt, r[col["solve_us"]], r[col["update_us"]], r[col["kind"]], r[col["flags"]]]
            values += [round(start[m] + r[col[f"cmd{m+1}"]] / 8 * step_deg, 5) for m in range(3)]
            values += [round(start[m] + r[col[f"ref{m+1}"]] / 8 * step_deg, 5) for m in range(3)]
            values += [cnt_per_step * r[col[f"step{m+1}"]] for m in range(3)]
            values += [r[col[f"down{m+1}"]] for m in range(3)]
            values += [r[col[f"down{m+1}"]] - cnt_per_step * r[col[f"step{m+1}"]] for m in range(3)]
            w.writerow(values)
    print(f"Wrote {target}: absolute joint angles (deg, + = down), CNT down from the first sample.")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("log", help="PuTTY session log (or any text file) with LOG begin ... LOG end blocks")
    parser.add_argument("--all", action="store_true", help="summarise every block, not only the last")
    parser.add_argument("--csv", help="write the last block (or --block) as CSV in degrees and CNT")
    parser.add_argument("--block", type=int, help="block number (1 = first) for --csv")
    args = parser.parse_args()
    blocks = read_blocks(args.log)
    if not blocks:
        print("No LOG begin ... LOG end block found: send * after the run and capture it with the PuTTY log.")
        return 1
    chosen = range(len(blocks)) if args.all else [len(blocks) - 1]
    for i in chosen:
        report(blocks[i], i + 1)
    if args.csv:
        index = (args.block or len(blocks)) - 1
        if not 0 <= index < len(blocks):
            print(f"--block {args.block}: the log has {len(blocks)} blocks")
            return 1
        write_csv(blocks[index], args.csv)
    return 0


if __name__ == "__main__":
    sys.exit(main())
