"""Outbound JSON webhook: one POST per state or fault change, signed so the receiver can
verify it came from this server. Standard library only."""
import hashlib
import hmac
import json
import queue
import threading
import time
import urllib.request


class Webhook:
    def __init__(self, url, secret="", opener=None, timeout=5, retries=3, start=True):
        self.url, self.secret, self.timeout, self.retries = url, secret, timeout, retries
        self.opener = opener or urllib.request.build_opener()
        self.q = queue.Queue(maxsize=500)
        self.sent = self.failed = 0
        self.thread = None
        if url and start:
            self.thread = threading.Thread(target=self._run, daemon=True)
            self.thread.start()

    @staticmethod
    def body(event):
        return json.dumps(event, separators=(",", ":"), sort_keys=True).encode()

    def signature(self, body):
        return hmac.new(self.secret.encode(), body, hashlib.sha256).hexdigest() if self.secret else ""

    def emit(self, event):
        """Queue an event; never blocks the ingest path and never raises."""
        if not self.url:
            return False
        try:
            self.q.put_nowait(event)
            return True
        except queue.Full:
            self.failed += 1
            return False

    def deliver(self, event):
        body = self.body(event)
        headers = {"Content-Type": "application/json", "User-Agent": "clipon-machine"}
        sig = self.signature(body)
        if sig:
            headers["X-Signature"] = "sha256=" + sig
        for attempt in range(self.retries):
            try:
                req = urllib.request.Request(self.url, body, headers)
                with self.opener.open(req, timeout=self.timeout) as r:
                    r.read()
                self.sent += 1
                return True
            except Exception as ex:   # never print the URL: it may carry a token
                last = type(ex).__name__
                time.sleep(min(2 ** attempt, 4) * 0.2)
        self.failed += 1
        print("Webhook delivery failed:", last, flush=True)
        return False

    def _run(self):
        while True:
            self.deliver(self.q.get())

    def drain(self):
        """Deliver everything queued, in this thread (used by tests and on shutdown)."""
        while True:
            try:
                ev = self.q.get_nowait()
            except queue.Empty:
                return
            self.deliver(ev)
