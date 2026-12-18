"""The gear lever panel: P R N, 1-8 and up/down buttons for the TCU.

Each button asks the TCU for a gear by writing ManualGear (and nothing
else) through gearlever.GearLever, then shows what the TCU read back.
The CAN work happens on a background thread so the screen never freezes;
this panel picks up the answer on its next refresh.

Safety, in plain words:
  * P and R need two clicks: the first turns the button red ("R?"), a
    second click within 3 seconds sends it. Anything else cancels.
  * The whole lever is greyed out in demo / replay, when no fresh data is
    arriving from the TCU, and while a request is still on its way.
  * It never saves, so a power cycle puts the TCU back to its saved gear.
"""
from __future__ import annotations

import threading
import time
from typing import Callable, Dict, Optional

from PySide6.QtCore import Qt
from PySide6.QtWidgets import QGridLayout, QHBoxLayout, QLabel, QPushButton, QVBoxLayout, QWidget

from ..gearlever import (EIGHTH, FIRST, GEAR_TEXT, NEEDS_CONFIRM, N, P, R, GearLever, LeverConfig,
                         LeverResult, expected_tcu_gear)
from . import theme

ARM_S = 3.0          # how long a first click on P or R stays armed
FRESH_S = 2.0        # TCU data older than this = "not connected"
CONFIRM_WAIT_S = 4.0  # after this long, say so if the TCU hasn't reached the gear


class GearLeverPanel(QWidget):
    def __init__(self, cfg: LeverConfig, lever: Optional[GearLever], off_reason: str = "",
                 text_of: Optional[Callable] = None, parent=None):
        super().__init__(parent)
        self.cfg = cfg
        self.lever = lever
        self.off_reason = off_reason or ("" if lever else "lever not available")
        self.text_of = text_of or (lambda name, v: "--" if v is None else f"{v:g}")
        self.selected: Optional[int] = None      # ManualGear as last read back from the TCU
        self.selected_at = 0.0
        self.asked: Optional[int] = None         # last gear we successfully sent
        self.asked_at = 0.0
        self.armed: Optional[int] = None         # P or R waiting for its second click
        self.armed_at = 0.0
        self.busy = False
        self.enabled_now = False
        self._result: Optional[LeverResult] = None   # handed over from the worker thread
        self._result_lock = threading.Lock()
        self._thread: Optional[threading.Thread] = None
        self._first_read_done = False
        self.last_message = ""

        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(4)
        self.buttons: Dict[int, QPushButton] = {}

        def make(code: int, text: str) -> QPushButton:
            b = QPushButton(text)
            b.setObjectName("leverBtn")
            b.setToolTip(f"Write ManualGear = {code} ({GEAR_TEXT[code]})"
                         + ("  -  needs a second click to confirm" if code in NEEDS_CONFIRM else ""))
            b.clicked.connect(lambda _c=False, c=code: self.click(c))
            self.buttons[code] = b
            return b

        prn = QHBoxLayout()
        prn.setSpacing(4)
        for code, text in ((P, "P"), (R, "R"), (N, "N")):
            prn.addWidget(make(code, text))
        lay.addLayout(prn)
        grid = QGridLayout()
        grid.setSpacing(4)
        for i in range(8):
            grid.addWidget(make(FIRST + i, str(i + 1)), i // 4, i % 4)
        lay.addLayout(grid)
        updown = QHBoxLayout()
        updown.setSpacing(4)
        self.down_btn = QPushButton("\u25bc Down")
        self.up_btn = QPushButton("\u25b2 Up")
        for b, d in ((self.down_btn, -1), (self.up_btn, +1)):
            b.setObjectName("leverBtn")
            b.setToolTip("One gear from the current selection (1st-8th only, stops at the ends)")
            b.clicked.connect(lambda _c=False, dd=d: self.click_step(dd))
            updown.addWidget(b)
        lay.addLayout(updown)

        self.sel_label = QLabel()
        self.tcu_label = QLabel()
        self.shift_label = QLabel()
        self.msg_label = QLabel()
        for lab in (self.sel_label, self.tcu_label, self.shift_label, self.msg_label):
            lab.setObjectName("leverText")
            lab.setWordWrap(True)
            lab.setTextFormat(Qt.RichText)
            lay.addWidget(lab)
        self._set_message(self.off_reason, theme.MUTED)
        self._set_enabled(False)

    # ---- buttons -----------------------------------------------------------
    def click(self, code: int) -> None:
        """A gear button was clicked."""
        if not self.enabled_now or self.busy:
            return
        if code in NEEDS_CONFIRM and self.armed != code:
            self.armed, self.armed_at = code, time.monotonic()
            self._set_message(f"Click <b>{GEAR_TEXT[code]}</b> again within {ARM_S:.0f} s to confirm",
                              theme.DANGER)
            self._paint_buttons()
            return
        self.armed = None
        self._start(lambda: self.lever.select(code), f"Sending {GEAR_TEXT[code]} ...")

    def click_step(self, direction: int) -> None:
        if not self.enabled_now or self.busy:
            return
        self.armed = None
        self._start(lambda: self.lever.step(direction), "Stepping " + ("up" if direction > 0 else "down") + " ...")

    def read_now(self) -> None:
        """Read ManualGear without writing (done once when the TCU appears)."""
        if self.lever is not None and not self.busy:
            self._start(self.lever.read, "")

    def _start(self, job: Callable[[], LeverResult], text: str) -> None:
        self.busy = True
        if text:
            self._set_message(text, theme.ACCENT)
        self._paint_buttons()

        def run():
            try:
                res = job()
            except Exception as err:      # never let the thread kill the GUI
                res = LeverResult(False, message=f"failed: {err}")
            with self._result_lock:
                self._result = res

        self._thread = threading.Thread(target=run, name="GearLever", daemon=True)
        self._thread.start()

    # ---- called by the main window about 25 times a second --------------
    def refresh(self, latest: Dict[str, float], latest_t: Dict[str, float], now: float) -> None:
        with self._result_lock:
            res, self._result = self._result, None
        if res is not None:
            self._take_result(res)

        # "Connected" = the TCU's gear reading is arriving.
        gear_name = self.cfg.gear
        fresh = gear_name is not None and now - latest_t.get(gear_name, 0) < FRESH_S
        if self.lever is None:
            reason = self.off_reason
        elif not fresh:
            reason = "No fresh data from the TCU - lever off"
        else:
            reason = ""
        ok = not reason
        if ok != self.enabled_now:
            self._set_enabled(ok)
            if not ok:
                self.armed = None
                self._set_message(reason, theme.MUTED)
            elif not self.last_message.startswith(("NOT", "failed")):
                self._set_message("Ready", theme.MUTED)
        if ok and not self._first_read_done and not self.busy:
            self._first_read_done = True
            self.read_now()

        if self.armed is not None and time.monotonic() - self.armed_at > ARM_S:
            self.armed = None
            self._set_message("Not confirmed - nothing sent", theme.MUTED)
            self._paint_buttons()

        self._show_tcu(latest)

    def _take_result(self, res: LeverResult) -> None:
        self.busy = False
        if res.readback is not None:
            self.selected, self.selected_at = res.readback, time.time()
        if res.ok and res.wanted is not None:
            self.asked, self.asked_at = res.wanted, time.monotonic()
        text = res.message
        if res.warnings:
            text += "<br><span style='color:%s'>\u26a0 %s</span>" % (theme.WARN, "<br>\u26a0 ".join(res.warnings))
        if res.ok:
            colour = theme.OK if res.wanted is not None else theme.MUTED
        else:
            colour = theme.DANGER if (res.message.startswith(("NOT", "failed", "not sent", "refused", "CAN busy"))) else theme.WARN
        self._set_message(text, colour)
        self._paint_buttons()

    def _show_tcu(self, latest: Dict[str, float]) -> None:
        if self.selected is None:
            self.sel_label.setText(f"<span style='color:{theme.MUTED}'>Selected (ManualGear):</span> --")
        else:
            at = time.strftime("%H:%M:%S", time.localtime(self.selected_at))
            self.sel_label.setText(f"<span style='color:{theme.MUTED}'>Selected (ManualGear):</span> "
                                   f"<b>{GEAR_TEXT.get(self.selected, self.selected)}</b> "
                                   f"<span style='color:{theme.MUTED}'>read back {at}</span>")
        gear = latest.get(self.cfg.gear) if self.cfg.gear else None
        gtext = self.text_of(self.cfg.gear, gear)
        status, colour = "", theme.TEXT
        if gear is not None and self.asked is not None:
            want = expected_tcu_gear(self.asked)
            sel = latest.get(self.cfg.selector) if self.cfg.selector else None
            reached = int(round(gear)) == want and (self.asked != P or sel is None or int(round(sel)) == 0)
            if reached:
                status, colour = " \u2713", theme.OK
            elif time.monotonic() - self.asked_at > CONFIRM_WAIT_S:
                status, colour = f"  (not in {GEAR_TEXT[self.asked]} yet)", theme.WARN
            else:
                status, colour = f"  (going to {GEAR_TEXT[self.asked]} ...)", theme.ACCENT
        self.tcu_label.setText(f"<span style='color:{theme.MUTED}'>TCU gear:</span> "
                               f"<b style='color:{colour}'>{gtext}{status}</b>")
        parts = []
        if self.cfg.time:
            v = latest.get(self.cfg.time)
            parts.append("--" if v is None else f"{v:.0f} ms")
        if self.cfg.result:
            parts.append(self.text_of(self.cfg.result, latest.get(self.cfg.result)))
        self.shift_label.setText(f"<span style='color:{theme.MUTED}'>Last shift:</span> {'  '.join(parts)}"
                                 if parts else "")

    # ---- looks -------------------------------------------------------------
    def _set_message(self, text: str, colour: str) -> None:
        self.last_message = text
        self.msg_label.setText(f"<span style='color:{colour}'>{text}</span>")

    def _set_enabled(self, on: bool) -> None:
        self.enabled_now = on
        self._paint_buttons()

    def _paint_buttons(self) -> None:
        usable = self.enabled_now and not self.busy
        for code, b in self.buttons.items():
            b.setEnabled(usable)
            armed = code == self.armed
            b.setText((GEAR_TEXT[code] if code <= N else str(code - FIRST + 1)) + ("?" if armed else ""))
            b.setProperty("armed", armed)
            b.setProperty("selected", code == self.selected)
            b.style().unpolish(b)
            b.style().polish(b)
        step_ok = usable and self.selected is not None and FIRST <= self.selected <= EIGHTH
        self.up_btn.setEnabled(step_ok and self.selected < EIGHTH)
        self.down_btn.setEnabled(step_ok and self.selected > FIRST)

    def shutdown(self) -> None:
        if self._thread is not None:
            self._thread.join(2.0)
        if self.lever is not None:
            self.lever.close()
