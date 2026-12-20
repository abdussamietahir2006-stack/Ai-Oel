"""Small helpers shared by every part: stamped tables, the summary file and figure stamping.

* save_table(name, headers, rows, title)  writes results/tables/<name>.txt (fixed width, for the
  console and the log) and results/tables/<name>.md (pipe table, pasted into the report).
  BOTH files start and end with the group stamp.
* update_summary({...}) merges key numbers into results/summary.json; the report builder fills
  the {{placeholders}} of report/report_template.md from that file, so the report always shows
  the numbers of the latest run.
* stamp_figure(fig) writes the stamp at the bottom of every matplotlib figure.
"""
import json

from config import STAMP, TABLES, SUMMARY_JSON


def fmt(x, digits=1):
    """Pretty number: ints with thousands separators, floats with `digits` decimals."""
    if x is None:
        return "n/a"
    if isinstance(x, str):
        return x
    if isinstance(x, bool):
        return "yes" if x else "no"
    if isinstance(x, int):
        return f"{x:,}"
    if x != x:                                   # NaN
        return "n/a"
    if float(x).is_integer() and abs(x) >= 100:
        return f"{int(x):,}"
    return f"{x:,.{digits}f}"


def save_table(name, headers, rows, title):
    """Write a stamped table as .txt and .md and return the .txt text (to print)."""
    cells = [[str(c) for c in r] for r in rows]
    widths = [max(len(h), *(len(r[i]) for r in cells)) if cells else len(h)
              for i, h in enumerate(headers)]
    line = lambda r: "  ".join(c.ljust(w) if i == 0 else c.rjust(w)
                               for i, (c, w) in enumerate(zip(r, widths)))
    txt = [STAMP, title, line(headers), "-" * (sum(widths) + 2 * (len(widths) - 1))]
    txt += [line(r) for r in cells] + [STAMP]
    text = "\n".join(txt)
    (TABLES / f"{name}.txt").write_text(text + "\n", encoding="utf-8")

    md = [f"| {' | '.join(headers)} |", "|" + "|".join("---" for _ in headers) + "|"]
    md += [f"| {' | '.join(r)} |" for r in cells]
    (TABLES / f"{name}.md").write_text("\n".join(md) + "\n", encoding="utf-8")
    return text


def update_summary(values):
    """Merge `values` into results/summary.json (numbers used by the report)."""
    data = json.loads(SUMMARY_JSON.read_text(encoding="utf-8")) if SUMMARY_JSON.exists() else {}
    data.update(values)
    SUMMARY_JSON.write_text(json.dumps(data, indent=2, sort_keys=True), encoding="utf-8")


def stamp_figure(fig, fontsize=7):
    """Group identification line at the bottom of a figure (required on every output).
    The font shrinks on narrow figures so the whole line always fits."""
    width_pt = fig.get_figwidth() * 72 * 0.95
    fontsize = min(fontsize, width_pt / (0.52 * len(STAMP)))
    fig.text(0.5, 0.005, STAMP, ha="center", va="bottom", fontsize=fontsize, color="#333333")


def banner(title):
    print("\n" + "=" * 100)
    print(title)
    print(STAMP)
    print("=" * 100)
