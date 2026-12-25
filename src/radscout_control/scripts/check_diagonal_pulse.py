#!/usr/bin/env python3
"""Separate transient diagonal transfer test; does not qualify sustained hold."""
from check_balance import main
from check_diagonal import trial

if __name__=="__main__":
    raise SystemExit(main(trial_fn=lambda args:trial(args,transient=True),description=__doc__))
