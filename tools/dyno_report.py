#!/usr/bin/env python3
"""Render a `tools/dyno_sweep.py` CSV as an HTML page of heatmaps (rows
engine speed, columns throttle): spark advance, injection time, manifold
pressure, mixture. Stdlib only; the page is self-contained.

The numbers come from a proprietary dump: write the page outside the repo.

Usage: python3 -I tools/dyno_report.py IN.csv OUT.html [--title TEXT]
"""
import csv, html, sys

FIELDS = [
    ("advance", "Spark advance", "° BTDC", "{:.1f}"),
    ("inj_ms", "Injection time", "ms", "{:.2f}"),
    ("map", "Manifold pressure (model)", "kPa", "{:.0f}"),
    ("lambda", "Mixture", "λ", "{:.2f}"),
]


def colour(t):
    """0..1 -> a perceptually even blue-to-orange ramp (light mode safe)."""
    stops = [(0.0, (49, 99, 168)), (0.5, (233, 233, 228)), (1.0, (204, 102, 31))]
    for (a, ca), (b, cb) in zip(stops, stops[1:]):
        if t <= b:
            u = (t - a) / (b - a) if b > a else 0
            return "rgb({},{},{})".format(*(round(x + (y - x) * u) for x, y in zip(ca, cb)))
    return "rgb(204,102,31)"


def table(rows, rpms, ths, key, unit, fmt):
    vals = [float(r[key]) for r in rows if r[key] not in ("", None)]
    lo, hi = min(vals), max(vals)
    out = ['<table><tr><th>rpm \\ throttle</th>' + "".join(f"<th>{t} %</th>" for t in ths) + "</tr>"]
    for rpm in rpms:
        out.append(f"<tr><th>{rpm}</th>")
        for t in ths:
            r = next((r for r in rows if r["rpm"] == rpm and r["throttle"] == t), None)
            if r is None or r[key] in ("", None):
                out.append("<td>–</td>")
                continue
            v = float(r[key])
            u = (v - lo) / (hi - lo) if hi > lo else 0.5
            ink = "#fff" if abs(u - 0.5) > 0.32 else "#1d1d1f"
            out.append(f'<td style="background:{colour(u)};color:{ink}">{fmt.format(v)}</td>')
        out.append("</tr>")
    out.append("</table>")
    return f"<p class=range>{fmt.format(lo)} to {fmt.format(hi)} {html.escape(unit)}</p>" + "".join(out)


def main():
    src, dst = sys.argv[1], sys.argv[2]
    title = sys.argv[sys.argv.index("--title") + 1] if "--title" in sys.argv else "ECU on the dyno"
    rows = list(csv.DictReader(open(src)))
    for r in rows:
        r["rpm"], r["throttle"] = int(r["rpm"]), int(r["throttle"])
    rpms = sorted({r["rpm"] for r in rows})
    ths = sorted({r["throttle"] for r in rows})
    parts = []
    for key, name, unit, fmt in FIELDS:
        parts.append(f"<h2>{html.escape(name)}</h2>" + table(rows, rpms, ths, key, unit, fmt))
    page = f"""<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>{html.escape(title)}</title>
<style>
body {{ font: 13px -apple-system, BlinkMacSystemFont, "Helvetica Neue", sans-serif; margin: 24px; color: #1d1d1f; background: #fff; }}
h1 {{ font-size: 20px; }} h2 {{ font-size: 15px; margin-top: 28px; }}
table {{ border-collapse: collapse; font-variant-numeric: tabular-nums; }}
th, td {{ padding: 4px 8px; text-align: right; border: 1px solid #ddd; }}
th {{ background: #f5f5f7; font-weight: 600; }}
.range, .note {{ color: #6e6e73; margin: 4px 0 8px; }}
</style></head><body>
<h1>{html.escape(title)}</h1>
<p class=note>The ECU's own code running in the emulator, its engine held at each speed on the
simulator's dyno. Spark advance and injection time are what the ECU commands; manifold
pressure and mixture come from the simulator's engine model. {len(rows)} points.</p>
{''.join(parts)}
</body></html>"""
    open(dst, "w").write(page)
    print(f"{len(rows)} points -> {dst}")


if __name__ == "__main__":
    main()
