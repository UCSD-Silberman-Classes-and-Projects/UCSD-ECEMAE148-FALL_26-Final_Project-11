"""OK/FAULT decision and fault patterns. Plain code: the LLM never decides any of this.

Each board shows ONE lit LED. Its colour is the board's status.
So a checkpoint result is a single comparison: expected colour vs detected colour.
"""
import json
import os


def check_scan(expected, msg):
    """expected: the colour that means OK at this checkpoint, e.g. "green".
    msg: the scan result from the vision node, e.g. {"cp": 2, "found": true, "color": "red"}

    Returns {"expected": "green", "actual": "red", "ok": False}.
    "actual" is one of the LED colours, or "none" / "multiple" / "not_found".
    Anything that isn't exactly the expected colour is a fault.
    """
    if not msg.get("found", True):
        actual = "not_found"
    else:
        actual = str(msg.get("color", "")).strip().lower() or "none"
    return {"expected": expected, "actual": actual, "ok": actual == expected}


def load_history(path, last_n):
    """Last N lap records from history.jsonl, oldest first (one JSON record per line)."""
    if not os.path.exists(path):
        return []
    with open(path) as f:
        laps = [json.loads(line) for line in f if line.strip()]
    return laps[-last_n:]


def append_history(path, record):
    """Add one lap to history.jsonl. Earlier laps are never rewritten."""
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "a") as f:
        f.write(json.dumps(record) + "\n")


def fault_patterns(history):
    """For each checkpoint that has faulted in the given laps:
    how many laps it was faulty, how many in a row up to now (streak), and what it showed last.

    history: lap records oldest first, each {"results": {cp: {"expected", "actual", "ok"}}}.
    Checkpoints that were missed (not scanned) in a lap are skipped for that lap.
    Returns a list, most serious first.
    """
    stats = {}
    for lap in history:
        for cp, r in lap.get("results", {}).items():
            s = stats.setdefault(int(cp), {"cp": int(cp), "laps_seen": 0, "faults": 0, "streak": 0,
                                           "last_actual": None, "expected": r["expected"]})
            s["laps_seen"] += 1
            if r["ok"]:
                s["streak"] = 0
            else:
                s["faults"] += 1
                s["streak"] += 1
            s["last_actual"] = r["actual"]

    out = [s for s in stats.values() if s["faults"] > 0]
    for s in out:
        if s["streak"] >= 3:
            s["kind"] = "persistent"                       # faulty 3+ laps in a row, right now
        elif s["streak"] >= 1 and s["faults"] >= 2:
            s["kind"] = "recurring"                        # faulty now, and before too
        elif s["streak"] >= 1:
            s["kind"] = "new"                              # faulty now, first time
        else:
            s["kind"] = "intermittent (currently OK)"      # faulted before, fine now
    rank = {"persistent": 0, "recurring": 1, "new": 2, "intermittent (currently OK)": 3}
    out.sort(key=lambda s: (rank[s["kind"]], -s["streak"], -s["faults"], s["cp"]))
    return out
