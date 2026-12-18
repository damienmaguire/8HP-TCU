"""Colours and the dark style sheet used by every part of the screen."""

BG = "#0d1016"          # window background
PANEL = "#151a23"       # card background
PANEL_EDGE = "#232a37"
TEXT = "#e6eaf2"
MUTED = "#7d8799"
ACCENT = "#36c5f0"      # normal value colour (cyan)
OK = "#3ddc84"
WARN = "#ffb020"
DANGER = "#ff4d5e"
COLD = "#5b8cff"

ZONE_COLOURS = {"warn": WARN, "danger": DANGER, "cold": COLD, "ok": OK}

# Line colours for graph traces, picked in order.
TRACE_COLOURS = ["#36c5f0", "#ffb020", "#3ddc84", "#ff6b9a", "#b38cff",
                 "#ffe066", "#4dd0c8", "#ff8a4d", "#9ad04d", "#e0e0e0"]

# Colour of a shift marker by shiftRes (0=OK, 1=Timeout, 2/3=Abort, 4=Safe).
RESULT_COLOURS = {0: "#3ddc84", 1: "#ffb020", 2: "#ff6b9a", 3: "#ff6b9a", 4: "#ff4d5e"}

STYLE = f"""
QWidget {{ background: {BG}; color: {TEXT}; font-family: 'Inter', 'Noto Sans', 'DejaVu Sans', sans-serif; font-size: 12px; }}
QFrame#card {{ background: {PANEL}; border: 1px solid {PANEL_EDGE}; border-radius: 10px; }}
QLabel#cardTitle {{ color: {MUTED}; font-size: 11px; font-weight: 600; letter-spacing: 1px; background: transparent; }}
QLabel#tileName {{ color: {MUTED}; font-size: 10px; background: transparent; }}
QLabel#tileValue {{ color: {TEXT}; font-size: 17px; font-weight: 600; background: transparent; }}
QPushButton, QToolButton, QComboBox {{ background: #1c2330; border: 1px solid {PANEL_EDGE}; border-radius: 6px; padding: 4px 10px; }}
QPushButton:hover, QToolButton:hover {{ border-color: {ACCENT}; }}
QPushButton:checked {{ background: #5a1f27; border-color: {DANGER}; color: white; }}
QPushButton#viewBtn {{ padding: 4px 16px; font-weight: 600; }}
QPushButton#viewBtn:checked {{ background: #1f3b52; border-color: {ACCENT}; color: white; }}
QStatusBar {{ background: {PANEL}; color: {MUTED}; }}
QMenu {{ background: {PANEL}; border: 1px solid {PANEL_EDGE}; }}
QMenu::item:selected {{ background: #243046; }}
QLabel#readonly {{ color: {OK}; font-weight: 600; background: transparent; }}
QLabel#writeBadge {{ color: {WARN}; font-weight: 600; background: transparent; }}
QLabel#leverText {{ background: transparent; font-size: 11px; }}
QPushButton#leverBtn {{ font-size: 15px; font-weight: 700; padding: 5px 4px; min-width: 26px; }}
QPushButton#leverBtn:disabled {{ color: #4a5263; border-color: #1c2230; }}
QPushButton#leverBtn[selected="true"] {{ background: #1f3b52; border-color: {ACCENT}; color: white; }}
QPushButton#leverBtn[armed="true"] {{ background: #7a1f2a; border-color: {DANGER}; color: white; }}
"""
