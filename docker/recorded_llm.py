"""Local HTTP proxy that answers the chat requests of the authors' nodes with recorded answers.

The nodes send their OpenAI requests through the proxy localhost:7980 of scripts/config.json.
A door-cost request gets the GPT-4o answer archived for that trial; a path-validation request
gets the answers archived for the same area path (first those of the same trial, in order, then
those of the same case). A path that was never recorded gets a hand-written rule, marked "rule".
"""
import json
import re
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import osmag_data as data

RESPONSE = "/NavigationEventMonitor_response_json_str"


def path_answers(trial):
    """(area path, recorded answer) pairs of one trial."""
    pairs, path = [], None
    for event in trial["events"]:
        if event["topic_name"] == "/areas_path":
            path = data.as_list(event["msg"])
        elif event["topic_name"] == RESPONSE and "is_Valid" in event["msg"]:
            pairs.append((path, event["msg"]))
    return pairs


class RecordedLlm:
    def __init__(self, case, index, port=7980):
        trials = data.recorded_trials(case)
        self.costs = next(e["msg"] for e in trials[index]["events"]
                          if e["topic_name"] == "/AccessCostEvaluator_response")
        self.own = path_answers(trials[index])
        self.others = [pair for i, t in enumerate(trials) if i != index for pair in path_answers(t)]
        self.closed = data.case_config(case)["closed_area"]
        self.used = []
        self.lock = threading.Lock()
        source = self

        class Handler(BaseHTTPRequestHandler):
            def do_POST(self):
                size = int(self.headers["Content-Length"])
                request = json.loads(self.rfile.read(size))
                with source.lock:
                    text = source.answer(request["messages"][-1]["content"])
                body = json.dumps({
                    "id": "recorded", "object": "chat.completion", "created": 0,
                    "model": request["model"],
                    "choices": [{"index": 0, "finish_reason": "stop",
                                 "message": {"role": "assistant", "content": text}}]}).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, *_args):
                pass

        self.server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def answer(self, prompt):
        if "Task: Path Validation" not in prompt:
            self.used.append({"kind": "door_costs", "source": "recorded"})
            return self.costs
        found = re.search(r"'shortest_path':\"(\[.*?\])\"", prompt)
        path = data.as_list(found.group(1))
        source = "rule"
        for name, pairs in (("trial", self.own), ("case", self.others)):
            match = next((p for p in pairs if p[0] == path), None)
            if match:
                source, text = name, match[1]
                if len([p for p in pairs if p[0] == path]) > 1:
                    pairs.remove(match)
                break
        if source == "rule":
            crossed = [a for a in path[1:] if a in self.closed]
            text = json.dumps({"is_Valid": not crossed, "areas_to_Avoid": crossed,
                               "areas_try_to_Avoid": []})
        self.used.append({"kind": "path", "source": source, "path": path, "answer": text})
        return f"```json\n{text}\n```"

    def close(self):
        self.server.shutdown()
        self.server.server_close()
