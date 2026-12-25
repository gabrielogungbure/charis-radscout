#!/usr/bin/env python3
"""One unsupported, bounded forward diagonal step cycle; no continuous trot."""
from check_balance import main
from check_diagonal import trial

if __name__=="__main__":
    raise SystemExit(main(trial_fn=lambda args:trial(args,forward=True),description=__doc__))
