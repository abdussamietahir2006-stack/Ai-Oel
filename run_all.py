"""ONE command that reproduces every table, figure and the report:

    py -3.14 -u run_all.py            (full run)
    py -3.14 -u run_all.py --quick    (skips the two slowest runs: UCS with the third twist,
                                       and IDS on the full task; every other number is the same)

The whole console output is also written to results/run_all_log.txt, line by line.
"""
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "src"))

from config import STAMP, RESULTS, SUMMARY_JSON           # noqa: E402


class Tee:
    """Write to the console and the log file at the same time."""
    def __init__(self, *streams):
        self.streams = streams

    def write(self, text):
        for s in self.streams:
            s.write(text)
            s.flush()

    def flush(self):
        for s in self.streams:
            s.flush()


def main():
    quick = "--quick" in sys.argv
    log = open(RESULTS / "run_all_log.txt", "w", encoding="utf-8")
    sys.stdout = Tee(sys.__stdout__, log)
    print(STAMP)
    print(f"run_all.py {'(quick mode)' if quick else '(full run)'} - started {time.strftime('%Y-%m-%d %H:%M:%S')}")
    if SUMMARY_JSON.exists():
        SUMMARY_JSON.unlink()                       # every number in the report comes from THIS run

    import instance, twists, peas, reflex_agent, problem, viz
    import heuristic_compare, inadmissible, memory_limit, experiments, twist3, report_builder

    shared = {}
    steps = [
        ("A1  instance + vectorised cost map", instance.main),
        ("A2  twists + solvability", twists.main),
        ("A2  city map", lambda: print("saved", viz.save_city_map(problem.load_problem(), "city_map.png"))),
        ("A2/A3 PEAS, environment, agent type", peas.main),
        ("A4  simple reflex agent", reflex_agent.main),
        ("B2  search formulation", problem.main),
        ("B3  heuristic tests + comparison", lambda: shared.update(b3=heuristic_compare.main())),
        ("B4  inadmissible heuristics", inadmissible.main),
        ("B5  IDS vs A* under a memory limit", lambda: memory_limit.main(full_task_ids=not quick)),
        ("C   experiments + ablation + routes", lambda: experiments.main(reuse=shared.get("b3"))),
        ("T3  third twist (carrying capacity)", lambda: twist3.main(run_ucs=not quick)),
        ("R   report (docx)", report_builder.main),
    ]
    times = []
    for name, fn in steps:
        t0 = time.perf_counter()
        fn()
        times.append((name, time.perf_counter() - t0))

    print("\n" + "=" * 60)
    print(STAMP)
    print(f"{'Step':<42}{'Time (s)':>10}")
    for name, t in times:
        print(f"{name:<42}{t:>10.1f}")
    print(f"{'TOTAL':<42}{sum(t for _, t in times):>10.1f}")
    print("Tables: results/tables/   Figures: results/figures/   Report: report/report.docx")
    print(STAMP)
    log.close()


if __name__ == "__main__":
    main()
