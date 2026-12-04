"""Check the email setup before a run.

    python test_email.py            send ONE real test email (needs MC_EMAIL_APP_PASSWORD set)
    python test_email.py preview    print the alert for every colour, send nothing

Works the same on the laptop (Windows) and the Pi.
"""
import smtplib
import socket
import sys

import config
import notifier


def preview():
    fake_results = [(1, c) for c in config.ALERT_STYLE]
    for cp, colour in fake_results:
        subject, body = notifier.fault_alert_text(cp, 1, {"actual": colour, "expected": "green", "ok": False})
        print("=" * 70)
        print("Subject: " + subject)
        print("-" * 70)
        print(body)
    print("=" * 70)


def send_test():
    print("From: %s" % config.EMAIL_FROM)
    print("To:   %s" % ", ".join(config.EMAIL_TO))
    if "your.robot.account" in config.EMAIL_FROM or "you@ucsd.edu" in config.EMAIL_TO:
        print("\nSTOP: EMAIL_FROM / EMAIL_TO in config.py are still the placeholders. Fill them in first.")
        return 1
    pw = config.EMAIL_APP_PASSWORD.replace(" ", "")
    if not pw:
        print("\nSTOP: MC_EMAIL_APP_PASSWORD is not set in this terminal.")
        print("  Windows PowerShell:  $env:MC_EMAIL_APP_PASSWORD = \"abcdabcdabcdabcd\"")
        print("  Pi (bash):           export MC_EMAIL_APP_PASSWORD=abcdabcdabcdabcd")
        return 1
    if len(pw) != 16:
        print("\nWarning: Gmail app passwords are 16 letters; this one is %d. Trying anyway..." % len(pw))

    config.EMAIL_APP_PASSWORD = pw
    config.EMAIL_ENABLED = True
    print("\nConnecting to %s:%d ..." % (config.SMTP_HOST, config.SMTP_PORT))
    try:  # do the steps one by one so a failure says WHICH step broke
        with smtplib.SMTP(config.SMTP_HOST, config.SMTP_PORT, timeout=15) as s:
            s.starttls()
            print("  connected")
            s.login(config.EMAIL_FROM, pw)
            print("  logged in")
    except smtplib.SMTPAuthenticationError:
        return login_failed()
    except OSError as e:          # timeout, no internet, blocked port
        print("\nFAILED to reach Gmail (%s)." % e)
        print("  No internet, or this network blocks email (port 587). Try the phone hotspot.")
        return 1

    subject, body = notifier.fault_alert_text(1, 0, {"actual": "red", "expected": "green", "ok": False})
    result = notifier.send_email("[TEST] " + subject, "THIS IS A TEST.\n\n" + body)
    print("  " + result)
    if result == "sent":
        print("\nOK. Check the inbox (and spam) of: " + ", ".join(config.EMAIL_TO))
        return 0
    return 1


def login_failed():
    print("\nFAILED to log in: Gmail rejected the account/password.")
    print("  - EMAIL_FROM must be the same Gmail account the app password was made on.")
    print("  - Use the 16-letter APP password, not the normal Gmail password.")
    print("  - The account needs 2-Step Verification on, or app passwords don't exist.")
    return 1


if __name__ == "__main__":
    sys.exit(preview() if sys.argv[1:] == ["preview"] else send_test())
