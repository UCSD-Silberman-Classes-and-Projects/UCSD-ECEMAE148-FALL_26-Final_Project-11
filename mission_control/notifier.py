"""Email alerts. With EMAIL_ENABLED = False, emails are written to DATA_DIR/outbox/ instead."""
import os
import smtplib
import time
from email.message import EmailMessage

import config


def send_email(subject, body, image_path=None):
    msg = EmailMessage()
    msg["Subject"] = subject
    msg["From"] = config.EMAIL_FROM
    msg["To"] = ", ".join(config.EMAIL_TO)
    msg.set_content(body)
    if image_path and os.path.exists(image_path):
        with open(image_path, "rb") as f:
            msg.add_attachment(f.read(), maintype="image", subtype="jpeg",
                               filename=os.path.basename(image_path))

    if not config.EMAIL_ENABLED:
        outbox = os.path.join(config.DATA_DIR, "outbox")
        os.makedirs(outbox, exist_ok=True)
        name = time.strftime("%Y%m%d_%H%M%S") + "_" + "".join(
            c if c.isalnum() else "_" for c in subject)[:50] + ".eml"
        with open(os.path.join(outbox, name), "wb") as f:
            f.write(bytes(msg))
        return "saved to outbox/" + name

    if not config.EMAIL_APP_PASSWORD:
        return "not sent: MC_EMAIL_APP_PASSWORD is not set"
    try:
        with smtplib.SMTP(config.SMTP_HOST, config.SMTP_PORT, timeout=20) as s:
            s.starttls()
            s.login(config.EMAIL_FROM, config.EMAIL_APP_PASSWORD)
            s.send_message(msg)
        return "sent"
    except Exception as e:  # network down, bad password, ...
        return "send failed: %s" % e


def fault_alert_text(cp, lap, result):
    """Instant alert, written by plain code so it never waits on the LLM.
    Worded per state (config.ALERT_STYLE); the action is the same one the lap report uses (config.LED_ACTIONS)."""
    name = config.CHECKPOINTS[cp]["name"]
    actual, expected = result["actual"], result["expected"]
    tag, headline = config.ALERT_STYLE.get(actual, ("FAULT", "Unexpected reading: %s" % actual))
    action = getattr(config, "LED_ACTIONS", {}).get(actual, "Check the board by hand")
    body = "\n".join([
        "%s - %s (lap %d)" % (headline, name, lap), "",
        "  Seen:     %s - %s" % (actual.upper(), config.LED_STATES.get(actual, actual)),
        "  Expected: %s - %s" % (expected.upper(), config.LED_STATES.get(expected, expected)), "",
        "What to do: " + action, "",
        "Time: " + time.strftime("%Y-%m-%d %H:%M:%S"),
        "The full lap report follows at the end of the lap."])
    subject = "[%s] %s: %s" % (tag, name, actual.upper())
    return subject, body
