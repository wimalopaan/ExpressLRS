"""Derive the default WSS access point password from the binding phrase."""
import re


def binding_phrase(define):
    """Return the phrase of a -DMY_BINDING_PHRASE define, or None."""
    match = re.search(r"MY_BINDING_PHRASE\s*=\s*(.*)$", define)
    if not match:
        return None
    phrase = match.group(1).strip()
    for quote in ('"', "'"):
        if len(phrase) >= 2 and phrase[0] == quote and phrase[-1] == quote:
            phrase = phrase[1:-1]
    return phrase


def default_password_flag(phrase):
    """Same limits as WmRxWebSocketSettings; None if the phrase is unusable."""
    if not phrase or not 8 <= len(phrase) <= 32 or any(not " " <= c <= "~" for c in phrase):
        return None
    return "-DWMRX_WSS_DEFAULT_PASSWORD=" + ",".join(str(ord(c)) for c in phrase)
