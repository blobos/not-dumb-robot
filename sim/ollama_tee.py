#!/usr/bin/env python3
"""Tee ollama traffic: print request + response bodies, forward to ollama.

The demo's prose lane (``sim/nav/llm.py``) POSTs one grounded sentence
request to ollama. This is a small local proxy that prints both bodies as
they pass through, so the presenter (or a debugging session) can see the
exact state summary that went in and the exact sentence that came out:

    python3 sim/ollama_tee.py                    # listens on 127.0.0.1:11435
    ROBOT_LLM_URL=http://127.0.0.1:11435 ./sim/demo.sh

On every POST it prints ``=== REQ <path> ===`` with the JSON body (indented;
raw text if not JSON), forwards the same bytes to the upstream ollama
(``http://127.0.0.1:11434`` by default), and prints ``--- RESP ---`` with the
response body. It then answers the caller with the upstream's bytes.

Contrast with ``journalctl -u ollama -f``: the service log shows ollama's own
access lines and timings (``[GIN] 200 | 834us | POST "/api/chat"``, runner
start-up) and never the message content. Only this tee shows the prompt and
reply text. ``sim/nav/llm.py``'s ``ROBOT_LLM_TIMEOUT`` (default 30 s) applies
to the request the tee forwards: a cold large-model load can exceed it and
then you see a REQ with no RESP.

Stdlib only; no dependency on this repo's venvs. Env overrides:

    OLLAMA_TEE_PORT       listen port (default 11435)
    OLLAMA_TEE_UPSTREAM   upstream base URL (default http://127.0.0.1:11434)

Elements: ``sim/nav/llm.py`` (the only caller), ``sim/README.md`` (the prose
lane section), ``Docs/Demo-Walkthrough.md`` (the pane set).
"""

import http.server
import json
import os
import sys
import urllib.error
import urllib.request

LISTEN_HOST = '127.0.0.1'
LISTEN_PORT = int(os.environ.get('OLLAMA_TEE_PORT') or 11435)
UPSTREAM = (os.environ.get('OLLAMA_TEE_UPSTREAM')
            or 'http://127.0.0.1:11434').rstrip('/')


class _Tee(http.server.BaseHTTPRequestHandler):
    """One POST: print the request body, forward it, print the response body."""

    def do_POST(self):  # noqa: N802 (http.server's spelling)
        try:
            length = int(self.headers.get('Content-Length', 0))
        except (TypeError, ValueError):
            length = 0
        body = self.rfile.read(length)
        print('\n=== REQ %s (%d bytes) ===' % (self.path, len(body)), flush=True)
        _print_json_or_raw(body)

        request = urllib.request.Request(
            UPSTREAM + self.path, data=body,
            headers={'Content-Type': 'application/json'})
        try:
            with urllib.request.urlopen(request) as response:
                out = response.read()
        except urllib.error.URLError as exc:
            # Upstream down: say so in the tee, and hand the caller a 502
            # rather than a traceback. llm.py turns that into its template.
            print('--- UPSTREAM ERROR: %s ---' % exc, flush=True)
            self.send_response(502)
            self.end_headers()
            return

        print('--- RESP (%d bytes) ---' % len(out), flush=True)
        _print_json_or_raw(out)
        self.send_response(200)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(out)))
        self.end_headers()
        self.wfile.write(out)

    def log_message(self, *args):
        """Silence the default per-request line; the bodies are the point."""


def _print_json_or_raw(data, limit=4000):
    """Indent JSON when it parses; otherwise print the raw text (bounded)."""
    text = data.decode('utf-8', 'replace')
    try:
        print(json.dumps(json.loads(text), indent=2, ensure_ascii=False)[:limit],
              flush=True)
    except (ValueError, TypeError):
        print(text[:limit], flush=True)


def main():
    server = http.server.HTTPServer((LISTEN_HOST, LISTEN_PORT), _Tee)
    print('ollama tee: http://%s:%d -> %s  (Ctrl-C to stop)'
          % (LISTEN_HOST, LISTEN_PORT, UPSTREAM), flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print()
    return 0


if __name__ == '__main__':
    sys.exit(main())