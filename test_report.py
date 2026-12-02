import json, urllib.request
from collections import Counter

laps = {
  "lap 1": {"CP1":"green","CP2":"red","CP3":"yellow","CP4":"not found"},
  "lap 2": {"CP1":"green","CP2":"red","CP3":"yellow","CP4":"off"},
  "lap 3": {"CP1":"blue", "CP2":"red","CP3":"green", "CP4":"off"},
}
MEANING = {"red":"faulty","off":"offline/no power","not found":"board not detected",
           "yellow":"degraded","blue":"under maintenance","green":"OK"}
RANK = ["red","off","not found","yellow","blue","green"]
n = len(laps)

facts = []
for cp in sorted(next(iter(laps.values()))):
    c = Counter(lap[cp] for lap in laps.values())
    worst = min(c, key=RANK.index)
    detail = ", ".join(f"{MEANING[s]} {k}/{n} laps" for s, k in sorted(c.items(), key=lambda x: RANK.index(x[0])))
    facts.append((RANK.index(worst), f"{cp}: {detail}"))
facts.sort()
fact_text = "\n".join(f"{i+1}. {f}" for i, (_, f) in enumerate(facts))

prompt = f"""An inspection robot finished {n} laps. Facts, ranked most to least urgent:
{fact_text}

Reply with exactly 2 lines and nothing else:
Summary: <one sentence on overall status>
Next action: <one sentence telling the team what to do about item 1>
Use only these facts. Do not add causes or details."""

body = json.dumps({"model":"llama3.2:3b","prompt":prompt,"stream":False,"options":{"temperature":0.1}}).encode()
req = urllib.request.Request("http://localhost:11434/api/generate", body, {"Content-Type":"application/json"})
llm = json.loads(urllib.request.urlopen(req).read())["response"].strip().splitlines()
llm = [l for l in llm if l.strip()]

print(f"LAP REPORT ({n} laps)\n")
print(llm[0] + "\n")
print("Checkpoints (most urgent first):\n" + fact_text + "\n")
print("\n".join(llm[1:]))
