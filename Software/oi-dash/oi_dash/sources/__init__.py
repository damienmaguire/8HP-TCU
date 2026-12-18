"""Where the numbers come from.

All data sources share one small interface (see base.py) so the screen does
not care whether values come from the real device over SDO, from passively
listening to broadcast CAN frames, from the built-in simulator, or from a
recorded CSV file.
"""
from .base import DataSource  # noqa: F401
