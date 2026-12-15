"""Two-way chat: commands and reply-based downtime tagging for Telegram and WhatsApp.

The command logic (ChatBot.handle) is plain text in, plain text out, so it is unit
tested without a network. Telegram is polled with getUpdates (no inbound port needed);
WhatsApp arrives on a webhook that must carry a valid X-Hub-Signature-256. Only
configured chat ids / numbers are answered; anyone else is ignored silently.
Standard library only."""
import hashlib
import hmac
import json
import re
import threading
import time
import urllib.parse
import urllib.request

TAG_RE = re.compile(r"\[#(\d{1,9})\]")
HELP = ("/status - every machine now\n/today - this shift: working %, idle cost, OEE\n"
        "/cost - idle cost and energy today\n/tag <id> <reason> - label a downtime\n"
        "Or reply to an idle alert with a reason, e.g. 'tool change'.")


def match_reason(text, reasons):
    """'tool change', 'TOOLCHANGE', 'no mat' -> 'Tool Change', 'No Material'. None if unclear."""
    key = re.sub(r"[^a-z]", "", text.lower())
    if len(key) < 3:
        return None
    hits = [r for r in reasons if re.sub(r"[^a-z]", "", r.lower()).startswith(key)]
    if len(hits) == 1:
        return hits[0]
    for r in reasons:
        if re.sub(r"[^a-z]", "", r.lower()) == key:
            return r
    return None


class ChatBot:
    def __init__(self, monitor, reasons):
        self.monitor, self.reasons = monitor, reasons

    # ----- commands -----

    def handle(self, text, reply_to_text=None, now=None):
        text = (text or "").strip()
        if not text:
            return ""
        now = time.time() if now is None else now
        head, _, rest = text.partition(" ")
        cmd = head.lower().split("@")[0]
        if cmd in ("/start", "/help", "help"):
            return HELP
        if cmd in ("/status", "status"):
            return self._status(now)
        if cmd in ("/today", "today"):
            return self._today(now)
        if cmd in ("/cost", "cost"):
            return self._cost(now)
        if cmd in ("/tag", "tag") or text.startswith("#"):
            return self._tag_by_id(text.lstrip("#") if text.startswith("#") else rest)
        if reply_to_text:
            m = TAG_RE.search(reply_to_text)
            if m:
                return self._tag(int(m.group(1)), text)
        return "I did not understand. Try /help."

    def _status(self, now):
        fleet = self.monitor.fleet(now)
        if not fleet["machines"]:
            return "No machines have reported yet."
        icon = {"ACTIVE": "🟢", "IDLE": "🟡", "OFF": "⚪", "FAULT": "🔴", "DETACHED": "🔴", "OFFLINE": "⚫"}
        lines = []
        for m in fleet["machines"]:
            line = f"{icon.get(m['state'], '')} {m['name']}: {m['state']}"
            if m["state"] == "IDLE" and m["open_idle"]:
                line += f" {int(m['open_idle']['seconds'] // 60)} min"
            if m.get("flags"):
                line += " [" + ", ".join(m["flags"]) + "]"
            lines.append(line)
        return "\n".join(lines)

    def _today(self, now):
        data = self.monitor.oee_all(now)
        cur = self.monitor.cfg.currency
        if not data["machines"]:
            return "No data yet today."
        lines = []
        for m in data["machines"]:
            o = m["oee"]
            part = f"OEE {100 * o['oee']:.0f}%" if o["oee"] is not None else "OEE n/a"
            line = (f"{m['name']}: {part}, working {100 * (o['availability'] or 0):.0f}%, "
                    f"{m['parts']} parts, idle {cur}{m['idle_cost']:,.0f}")
            s = m["stops"]
            if sum(v["count"] for v in s.values()):
                line += ", stops " + "/".join(f"{s[c]['count']} {c.lower()}" for c in ("Micro", "Minor", "Major"))
            lines.append(line)
        lines.append(f"Plant OEE {100 * data['plant_oee']:.0f}%" if data["plant_oee"] is not None else "")
        return "\n".join(l for l in lines if l)

    def _cost(self, now):
        data = self.monitor.oee_all(now)
        cur = self.monitor.cfg.currency
        e = data["energy"]
        return (f"Idle cost today: {cur}{data['idle_cost']:,.0f}\n"
                f"Energy today: {e['kwh_total']:.1f} kWh ({cur}{e['cost_total']:,.0f}), of which idle "
                f"{e['kwh_idle']:.1f} kWh ({cur}{e['cost_idle']:,.0f}, {100 * e['idle_share']:.0f}%)\n"
                f"Idle with nobody there: {e['kwh_unattended']:.1f} kWh ({cur}{e['cost_unattended']:,.0f})")

    def _tag_by_id(self, rest):
        m = re.match(r"\s*#?(\d{1,9})\s+(.+)$", rest or "")
        if not m:
            return "Use: /tag <id> <reason>. Reasons: " + ", ".join(self.reasons)
        return self._tag(int(m.group(1)), m.group(2))

    def _tag(self, event_id, text):
        reason = match_reason(text, self.reasons)
        if not reason:
            return "Which reason? " + ", ".join(self.reasons)
        try:
            self.monitor.tag(event_id, reason)
        except KeyError:
            return f"No downtime #{event_id}."
        return f"Tagged #{event_id} as {reason}. Thanks."


# ---------- Telegram (getUpdates) ----------

def telegram_updates(updates, allowed_chats):
    """Yield (chat_id, text, reply_to_text, message_id) for messages from allowed chats."""
    for u in updates:
        msg = u.get("message") or {}
        chat = str((msg.get("chat") or {}).get("id", ""))
        if chat not in allowed_chats or not msg.get("text"):
            continue
        yield chat, msg["text"], (msg.get("reply_to_message") or {}).get("text"), msg.get("message_id")


class TelegramPoller:
    def __init__(self, bot, env, opener=None):
        self.bot, self.env = bot, env
        self.token = env.get("TELEGRAM_BOT_TOKEN", "")
        self.allowed = {c for c in (env.get("TELEGRAM_CHAT_ID", ""), env.get("TELEGRAM_SUPERVISOR_CHAT_ID", ""),
                                    env.get("TELEGRAM_MANAGER_CHAT_ID", "")) if c}
        self.opener = opener or urllib.request.build_opener()
        self.offset = 0

    def _call(self, method, payload, timeout=40):
        req = urllib.request.Request(f"https://api.telegram.org/bot{self.token}/{method}",
                                     json.dumps(payload).encode(), {"Content-Type": "application/json"})
        with self.opener.open(req, timeout=timeout) as r:
            return json.loads(r.read())

    def poll_once(self):
        res = self._call("getUpdates", {"offset": self.offset, "timeout": 25, "allowed_updates": ["message"]})
        updates = res.get("result", [])
        for u in updates:
            self.offset = max(self.offset, u["update_id"] + 1)
        for chat, text, reply_to, mid in telegram_updates(updates, self.allowed):
            answer = self.bot.handle(text, reply_to)
            if answer:
                self._call("sendMessage", {"chat_id": chat, "text": answer, "reply_to_message_id": mid}, 15)
        return len(updates)

    def run(self):
        while True:
            try:
                self.poll_once()
            except Exception as ex:   # the token is in the URL: never print the message
                print("Telegram poll failed:", type(ex).__name__, flush=True)
                time.sleep(10)

    def start(self):
        if self.token and self.allowed:
            threading.Thread(target=self.run, daemon=True).start()
            return True
        return False


# ---------- WhatsApp Cloud API webhook ----------

def whatsapp_signature_ok(app_secret, body, header):
    if not app_secret or not header.startswith("sha256="):
        return False
    good = hmac.new(app_secret.encode(), body, hashlib.sha256).hexdigest()
    return hmac.compare_digest(good, header[7:])


def whatsapp_messages(payload, allowed_numbers):
    """Yield (from_number, text) for text messages from allowed numbers."""
    allowed = {re.sub(r"\D", "", n) for n in allowed_numbers}
    for entry in payload.get("entry", []):
        for change in entry.get("changes", []):
            for msg in (change.get("value") or {}).get("messages", []):
                sender = re.sub(r"\D", "", msg.get("from", ""))
                body = (msg.get("text") or {}).get("body")
                if sender and sender in allowed and body:
                    yield sender, body


def whatsapp_reply_payload(phone_number_id, to, text):
    return {"messaging_product": "whatsapp", "to": to, "type": "text", "text": {"body": text[:1000]}}


def parse_form(body):
    return {k: v[0] for k, v in urllib.parse.parse_qs(body.decode("utf-8", "replace")).items()}
