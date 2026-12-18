import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tests"))
# Run Qt without a screen.
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
