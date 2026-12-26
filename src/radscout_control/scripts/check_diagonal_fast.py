#!/usr/bin/env python3
"""Three faster unsupported forward diagonal cycles; not a continuous trot."""
from pathlib import Path
from check_balance import main
from check_diagonal import trial
from diagonal_core import REPEATED_CYCLES

def options(parser):
    parser.add_argument("--baseline-report",type=Path,help="Successful standard repeated-run summary.json from equivalent local simulator conditions; default: fixed headless CI reference")


if __name__=="__main__":
    raise SystemExit(main(trial_fn=lambda args:trial(args,forward=True,cycles=REPEATED_CYCLES,fast=True),description=__doc__,configure_parser=options))
