# Copyright 2026 Actua Contributors
# SPDX-License-Identifier: Apache-2.0

"""Module entrypoint for `python -m actua_py.eval_scenario_c`."""

from actua.eval_scenario_c import evaluate_scenario_c, main

__all__ = ["evaluate_scenario_c", "main"]

if __name__ == "__main__":
    raise SystemExit(main())
