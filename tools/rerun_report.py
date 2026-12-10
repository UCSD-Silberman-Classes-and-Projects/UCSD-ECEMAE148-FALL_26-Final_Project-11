"""Write the lap report again from data already collected - no driving needed.

Uses the laps saved in ~/mission_data/history.jsonl (mission control writes one line per lap).
Useful when Ollama wasn't reachable during the run and the email fell back to the template.

Run on the Pi (not in the container), with Ollama reachable:
  export MC_OLLAMA_URL=http://<mac-ip>:11434
  ~/env/bin/python ~/gpscar/tools/rerun_report.py              report for the most recent lap
  ~/env/bin/python ~/gpscar/tools/rerun_report.py --list       show the saved laps
  ~/env/bin/python ~/gpscar/tools/rerun_report.py --pick 3     report for saved lap #3 from the list
  ... add --email to also email it (same inbox as the lap reports)
"""
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "mission_control"))
import config      # noqa: E402
import checker     # noqa: E402
import llm         # noqa: E402
import notifier    # noqa: E402


def main():
    args = sys.argv[1:]
    if not os.path.exists(config.HISTORY_FILE):
        print("No saved laps yet:", config.HISTORY_FILE)
        return
    with open(config.HISTORY_FILE) as f:
        laps = [json.loads(line) for line in f if line.strip()]
    if not laps:
        print("No saved laps yet.")
        return

    if "--list" in args:
        for i, rec in enumerate(laps, 1):
            when = time.strftime("%Y-%m-%d %H:%M", time.localtime(rec.get("t", 0)))
            st = rec.get("status", {})
            print("#%-3d %s  run %s lap %s  %s" % (i, when, rec.get("run_id", "?"), rec.get("lap", "?"),
                  "  ".join("CP%s %s" % (cp, st[cp]) for cp in sorted(st))))
        return

    idx = len(laps)
    if "--pick" in args:
        idx = int(args[args.index("--pick") + 1])
    rec = laps[idx - 1]
    history = laps[:idx][-config.HISTORY_LAPS_FOR_PATTERNS:]       # the laps up to and including this one
    results = {cp: {"status": rec["status"][cp], "result": rec.get("results", {}).get(cp)}
               for cp in rec.get("status", {})}
    lap = rec.get("lap", 1)

    print("Lap #%d (run %s, lap %s) - asking %s ..." % (idx, rec.get("run_id", "?"), lap, config.OLLAMA_URL))
    t0 = time.time()
    text, source = llm.lap_report(lap, results, checker.fault_patterns(history), len(history))
    print("(%s, %.1f s)\n" % ("LLM" if source == "llm" else "template - Ollama not reachable", time.time() - t0))
    print(text)

    out = os.path.join(config.DATA_DIR, "reports", "rerun_%s_lap%s.txt" % (rec.get("run_id", "x"), lap))
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, "w") as f:
        f.write(text + "\n")
    print("\nsaved:", out)

    if "--email" in args:
        n_fault = sum(1 for r in results.values() if r["status"] == "fault")
        subject = "Inspection report - lap %s: %s" % (
            lap, "all clear" if n_fault == 0 else "%d checkpoint(s) with faults" % n_fault)
        print("email:", notifier.send_email(subject, text))


if __name__ == "__main__":
    main()
