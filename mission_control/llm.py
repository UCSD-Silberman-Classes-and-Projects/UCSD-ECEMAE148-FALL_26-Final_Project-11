"""LLM layer: writes the end-of-lap report and ranks faults using Ollama.

The LLM never decides OK/FAULT. It gets results that plain code already checked,
plus fault statistics that plain code already counted, and writes them up.
If Ollama can't be reached, a plain template report is used instead.
"""
import json
import urllib.request

import config


def _ollama(prompt):
    body = json.dumps({"model": config.OLLAMA_MODEL, "prompt": prompt, "stream": False,
                       "options": {"temperature": 0.2}}).encode()
    req = urllib.request.Request(config.OLLAMA_URL.rstrip("/") + "/api/generate", data=body,
                                 headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=config.OLLAMA_TIMEOUT_S) as r:
        return json.loads(r.read().decode())["response"].strip()


def _action(state):
    """The fixed action for a detected state (decided by code, never by the LLM)."""
    return getattr(config, "LED_ACTIONS", {}).get(state, "Check by hand")


def _results_table(lap_results):
    lines = []
    for cp in sorted(lap_results, key=int):
        info = lap_results[cp]
        name = config.CHECKPOINTS[int(cp)]["name"]
        if info["status"] == "missed":
            lines.append("%s: NOT SCANNED (no result before the car moved on)" % name)
            continue
        r = info["result"]
        lines.append("%s: expected %s, detected %s (%s) -> %s" % (
            name, r["expected"], r["actual"], config.LED_STATES.get(r["actual"], r["actual"]),
            "OK" if r["ok"] else "FAULT - action: " + _action(r["actual"])))
    return "\n".join(lines)


def _patterns_table(patterns, n_laps):
    if not patterns:
        return "No faults in the last %d lap(s)." % n_laps
    lines = []
    for p in patterns:
        if p["streak"] == 0:      # faulty before, OK now
            action = getattr(config, "ACTION_INTERMITTENT", "Watch - faulty before, OK now")
        else:
            action = _action(p["last_actual"])
        lines.append("%s: %s - faulty in %d of the last %d laps, %d in a row now, last showed %s (%s) -> action: %s" % (
            config.CHECKPOINTS[p["cp"]]["name"], p["kind"], p["faults"], p["laps_seen"], p["streak"],
            p["last_actual"], config.LED_STATES.get(p["last_actual"], p["last_actual"]), action))
    return "\n".join(lines)


def _template_report(lap, lap_results, patterns, n_laps):
    n_fault = sum(1 for i in lap_results.values() if i["status"] == "fault")
    n_ok = sum(1 for i in lap_results.values() if i["status"] == "ok")
    n_missed = sum(1 for i in lap_results.values() if i["status"] == "missed")
    out = ["Lap %d inspection summary: %d checkpoint(s) OK, %d with faults, %d not scanned."
           % (lap, n_ok, n_fault, n_missed), "", "Results:", _results_table(lap_results), "",
           "Fault history (last %d laps), most serious first:" % n_laps, _patterns_table(patterns, n_laps),
           "", "(Template report - the LLM was not reachable.)"]
    return "\n".join(out)


def lap_report(lap, lap_results, patterns, n_laps):
    """Returns (text, source) where source is 'llm' or 'template'."""
    meanings = "\n".join("  %s = %s" % (k, v) for k, v in config.LED_STATES.items())
    prompt = f"""You are the reporting system of an autonomous inspection robot that drives a loop
and inspects status boards at checkpoints. Each board lights ONE LED; its colour is the status:
{meanings}

Write a short maintenance report for the team for lap {lap}. Use ONLY the data below.
Do not invent checkpoints, LEDs, colours, causes or numbers that are not in the data.
Each fault line ends with "-> action: ...". Use EXACTLY that action for that checkpoint.
Never suggest a different action, and never suggest repairs for a board under maintenance (blue).

Structure (use these headings as plain text, do not number the headings):
Summary: one sentence on overall status.
Priority actions: numbered list, most urgent first. Persistent faults (several laps in a row)
   come before new ones. One line each: which checkpoint, what was seen, and its given action.
Watch list: anything intermittent or currently OK but faulty before. Write "None" if empty.
Keep it under 150 words. Plain text, no markdown headings.

THIS LAP (already checked by the robot):
{_results_table(lap_results)}

FAULT HISTORY over the last {n_laps} laps (already counted, most serious first):
{_patterns_table(patterns, n_laps)}
"""
    try:
        return _ollama(prompt), "llm"
    except Exception as e:
        return _template_report(lap, lap_results, patterns, n_laps) + "\n(Ollama error: %s)" % e, "template"
