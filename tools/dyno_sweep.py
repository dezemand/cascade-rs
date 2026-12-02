#!/usr/bin/env python3
"""Put the simulated engine on a dyno and read what the ECU commands.

For each engine speed and throttle opening, `ecusim set rpm N` holds the
engine at that speed (the closed-loop model's dyno, which also motors it
through a fuel cut), then the ECU's own outputs are read from the status
line: spark advance, injection time, idle air, plus manifold pressure,
mixture and the model's torque (model units, not a measured curve).

Needs a running `ecusim serve` with the engine running and warm. Each point
settles 5 s (simulated): shorter catches the ECU mid-transient. Working an
engine hard at 0 km/h makes the ECU store P0501 (vehicle speed sensor), as
on a real engine dyno. Prints a
table of each quantity (rows rpm, columns throttle) and writes all points
as CSV. Results come from a proprietary dump: keep them out of the repo.

Usage: python3 -I tools/dyno_sweep.py [--socket PATH] [--ecusim BIN]
           [--rpm 1000,2000,...] [--throttle 0,10,...] [--settle S]
           [--time N] [--csv OUT.csv]
"""
import csv, os, subprocess, sys, time

ARGS = sys.argv[1:]


def opt(name, default):
    return ARGS[ARGS.index(name) + 1] if name in ARGS else default


ECUSIM = opt("--ecusim", os.path.join(os.path.dirname(__file__), "..", "target", "release", "ecusim"))
SOCKET = opt("--socket", None)
RPMS = [int(x) for x in opt("--rpm", "1000,1500,2000,2500,3000,3500,4000,4500,5000,5500,6000").split(",")]
THROTTLES = [int(x) for x in opt("--throttle", "0,5,10,15,20,30,40,60,80,100").split(",")]
SETTLE = float(opt("--settle", "5.0"))
TIME = opt("--time", "1")
OUT = opt("--csv", None)
FIELDS = ["map", "advance", "inj_ms", "lambda", "torque", "idle_air"]


def ecusim(*a):
    cmd = [ECUSIM] + (["--socket", SOCKET] if SOCKET else []) + list(a)
    return subprocess.run(cmd, capture_output=True, text=True, check=True).stdout


def status():
    kv = {}
    for tok in ecusim("status").split():
        if "=" in tok:
            k, v = tok.split("=", 1)
            kv[k] = v
    return kv


def num(v):
    try:
        return float(v.split("/")[0])
    except (ValueError, AttributeError):
        return None


def main():
    st = status()
    if st.get("engine") != "running":
        sys.exit(f"the engine is not running (engine={st.get('engine')}); start it first")
    ecusim("set", "gear", "n", "brake", "0", "time", TIME)
    rows = []
    try:
        for rpm in RPMS:
            ecusim("set", "rpm", str(rpm))
            for th in THROTTLES:
                ecusim("set", "throttle", str(th))
                time.sleep(SETTLE / float(TIME))
                # average a few readings: the engine's torque wanders
                reads = []
                for _ in range(3):
                    reads.append(status())
                    time.sleep(0.15)
                row = {"rpm": rpm, "throttle": th}
                for f in FIELDS:
                    vals = [num(r.get(f)) for r in reads]
                    vals = [v for v in vals if v is not None]
                    row[f] = round(sum(vals) / len(vals), 2) if vals else None
                rows.append(row)
                print(f"  {rpm:5d} rpm {th:3d} %: " + " ".join(f"{f}={row[f]}" for f in FIELDS),
                      file=sys.stderr)
    finally:
        ecusim("set", "rpm", "0", "throttle", "0", "time", "1")
    for f in ["advance", "inj_ms", "map", "lambda"]:
        print(f"\n{f} (rows rpm, columns throttle %)")
        print("rpm   " + "".join(f"{t:>7d}" for t in THROTTLES))
        for rpm in RPMS:
            cells = [r[f] for r in rows if r["rpm"] == rpm]
            print(f"{rpm:<6d}" + "".join(f"{c:>7.1f}" if c is not None else "      -" for c in cells))
    if OUT:
        with open(OUT, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=["rpm", "throttle"] + FIELDS)
            w.writeheader()
            w.writerows(rows)
        print(f"\n{len(rows)} points -> {OUT}", file=sys.stderr)


if __name__ == "__main__":
    main()
