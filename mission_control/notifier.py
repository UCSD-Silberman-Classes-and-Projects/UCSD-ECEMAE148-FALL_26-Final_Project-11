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
    """Instant alert, written by plain code so it never waits on the LLM."""
    name = config.CHECKPOINTS[cp]["name"]
    meaning = config.LED_STATES.get(result["actual"], result["actual"])
    want = config.LED_STATES.get(result["expected"], result["expected"])
    body = "\n".join([
        "Inspection robot: fault at %s (lap %d)" % (name, lap), "",
        "  Detected: %s - %s" % (result["actual"].upper(), meaning),
        "  Expected: %s - %s" % (result["expected"].upper(), want), "",
        "Full lap report follows at the end of the lap."])
    subject = "[FAULT] %s: %s" % (name, result["actual"].upper())
    return subject, body
