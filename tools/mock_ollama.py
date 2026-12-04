"""Pretend Ollama server for testing mission control without the real LLM.

    python3 mock_ollama.py          # listens on :11434
Then set MC_OLLAMA_URL=http://127.0.0.1:11434 when starting mission control.
It answers /api/generate with a short report built from the fault lines in the prompt.
"""
import json
from http.server import BaseHTTPRequestHandler, HTTPServer


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def do_POST(self):
        body = json.loads(self.rfile.read(int(self.headers["Content-Length"])).decode())
        prompt = body.get("prompt", "")
        this_lap = prompt.split("THIS LAP")[1].split("FAULT HISTORY")[0]
        history = prompt.split("FAULT HISTORY")[1]
        faults = [l.strip() for l in this_lap.splitlines() if "FAULT" in l or "NOT SCANNED" in l]
        hist = [l.strip() for l in history.splitlines() if l.strip().startswith("CP")]
        if not faults:
            text = "All checkpoints passed inspection this lap.\n\nPriority actions:\nNone.\n\nWatch list:\n"
            text += "\n".join("- " + h for h in hist) if hist else "None"
        else:
            text = "%d issue(s) found this lap.\n\nPriority actions:\n" % len(faults)
            ordered = [h for h in hist if "persistent" in h] + [h for h in hist if "persistent" not in h]
            for i, h in enumerate(ordered or faults, 1):
                text += "%d. %s - inspect and repair.\n" % (i, h)
            text += "\nWatch list:\nNone"
        text += "\n\n(mock LLM)"
        out = json.dumps({"model": body.get("model"), "response": text, "done": True}).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(out)))
        self.end_headers()
        self.wfile.write(out)


if __name__ == "__main__":
    HTTPServer(("0.0.0.0", 11434), H).serve_forever()
