"""Entry point: `python -m beampilot`."""

from __future__ import annotations

import sys

from beampilot.app.main import main


if __name__ == "__main__":
    sys.exit(main())
