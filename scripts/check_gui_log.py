"""Check successful Harmonic GUI plugin-load messages, including coloured logs."""
import argparse
from pathlib import Path
import re

REQUIRED_PLUGINS = (
    "MinimalScene", "GzSceneManager", "InteractiveViewControl", "EntityTree",
)
# ANSI CSI sequences may appear inside the message, including inside brackets.
ANSI_CSI = re.compile(r"\x1b\[[0-?]*[ -/]*[@-~]")


def missing_gui_plugins(log: str) -> tuple[str, ...]:
    clean = ANSI_CSI.sub("", log)
    return tuple(
        name for name in REQUIRED_PLUGINS
        if f"[GUI] [Msg] Loaded plugin [{name}] from path [" not in clean
    )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    args = parser.parse_args()
    missing = missing_gui_plugins(args.log.read_text(encoding="utf-8", errors="replace"))
    if missing:
        print("Awaiting successful GUI plugin-load records: " + ", ".join(missing))
        return 1
    print("All required GUI plugins reported successful loading.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
