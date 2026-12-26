#!/usr/bin/env python3
"""Three wider unsupported forward diagonal cycles; not a continuous trot."""
from check_balance import main
from check_diagonal import trial
from diagonal_core import REPEATED_CYCLES

if __name__=="__main__":
    raise SystemExit(main(trial_fn=lambda args:trial(args,forward=True,cycles=REPEATED_CYCLES,fast=True,wide=True),description=__doc__))
