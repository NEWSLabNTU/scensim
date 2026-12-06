"""The play_launch web UIs bind loopback unless SCENSIM_WEB_HOST opens them (scensim #179):
every --web-addr the justfile starts a launch with takes its host from that host setting,
default 127.0.0.1, and none names every interface. Pure: reads the justfile."""
import re
from pathlib import Path

JUSTFILE = Path(__file__).resolve().parents[1] / "justfile"
WANT = "--web-addr ${SCENSIM_WEB_HOST:-127.0.0.1}:"


def starts():
    """(line number, line) of every play_launch start with a web UI."""
    return [(n, ln) for n, ln in enumerate(JUSTFILE.read_text().splitlines(), 1)
            if re.search(r"play_launch launch .*--web-addr", ln) and not ln.lstrip().startswith("#")]


def test_there_are_web_uis():
    assert len(starts()) >= 6


def test_every_web_ui_is_loopback_unless_opened():
    bad = [f"justfile:{n}: {ln.strip()}" for n, ln in starts() if WANT not in ln]
    assert not bad, "\n".join(bad)


def test_no_web_ui_on_every_interface():
    text = JUSTFILE.read_text()
    assert not re.search(r"--web-addr\s+(0\.0\.0\.0|\*|\[::\])", text)


def test_finding_a_stack_by_its_web_port_takes_any_host():
    # the recipes that find a running stack by its port match whatever host it was given
    for n, ln in enumerate(JUSTFILE.read_text().splitlines(), 1):
        if "grep -q -- \"--web-addr" in ln:
            assert "--web-addr [^ ]*:" in ln, f"justfile:{n}"
