#!/usr/bin/env python3
"""RoboArm console: set up, centre, move and monitor the arm's HD1910M servos over USB.

    python roboarm_console.py            # find the URT-2 USB board and open the console
    python roboarm_console.py --demo     # try it with a simulated arm, no hardware needed
    python roboarm_console.py --check    # print what is on the bus and exit (changes nothing)
    python roboarm_console.py --port /dev/ttyACM1   (Windows: --port COM5)
"""
from __future__ import annotations

import argparse
import sys
import time
from collections import deque

from rich.markup import escape
from textual import work
from textual.app import App, ComposeResult
from textual.binding import Binding
from textual.containers import Horizontal, Vertical, VerticalScroll
from textual.screen import ModalScreen
from textual.widgets import (
    Button, Checkbox, DataTable, Footer, Header, Input, Label, RadioButton, RadioSet, RichLog, Select,
    Sparkline, Static, TabbedContent, TabPane,
)
from textual.worker import get_current_worker

from arm import (
    BRACKET_JOINTS, DOCK_POSE, GRIPPER_CLOSED_DEG, JOINTS, MAX_SPEED_DPS, MODE_LABELS, SETTINGS, Arm, JointState,
    deg_from_pos,
)
from hd1910 import (
    ADDR_MODE, ADDR_OFFSET, ADDR_TORQUE, MODE_CURRENT, MODE_POSITION, MODE_SPEED, Bus, SerialTransport,
    SimTransport, find_urt2_port, status_problems,
)

POLL_S = 0.05
JOINT_BY_ID = {j.id: j for j in JOINTS}
MODE_ORDER = [MODE_POSITION, MODE_SPEED, MODE_CURRENT]
# per mode: (unit, small step, big step)
STEPS = {MODE_POSITION: ("deg", 1, 10), MODE_SPEED: ("deg/s", 1, 10), MODE_CURRENT: ("mA", 10, 50)}


def mode_name(mode) -> str:
    if mode in MODE_LABELS:
        return MODE_LABELS[mode]
    return "factory setting" if mode == 4 else f"unknown ({mode})"


def health(st: JointState) -> str:
    f = st.fb
    if not st.online or f is None:
        return "[red]not connected[/]"
    problems = status_problems(f.status)
    if f.volt and f.volt < 4.8:
        problems.append("supply voltage low")
    if f.temp >= 60:
        problems.append("getting hot")
    return "[yellow]" + ", ".join(problems) + "[/]" if problems else "[green]OK[/]"


def angle_bar(angle: float | None, lo: float, hi: float, goal: float | None = None, width: int = 41) -> str:
    cells = ["─"] * width
    pos = lambda a: int(round((max(lo, min(hi, a)) - lo) / (hi - lo) * (width - 1)))
    cells[pos(0)] = "┼"
    if goal is not None:
        cells[pos(goal)] = "[yellow]◇[/]"
    if angle is not None:
        cells[pos(angle)] = "[bold cyan]●[/]"
    return f"{lo:+5.0f}° " + "".join(cells) + f" {hi:+.0f}°"


# ---- dialogs ------------------------------------------------------------------------------
class Confirm(ModalScreen[bool]):
    def __init__(self, title: str, body: str, yes: str = "Yes, do it", no: str = "Cancel"):
        super().__init__()
        self.title_, self.body, self.yes, self.no = title, body, yes, no

    def compose(self) -> ComposeResult:
        with Vertical(classes="dialog"):
            yield Label(self.title_, classes="dialog-title")
            yield Static(self.body)
            with Horizontal(classes="dialog-buttons"):
                yield Button(self.yes, variant="primary", id="yes")
                yield Button(self.no, id="no")

    def on_button_pressed(self, e: Button.Pressed) -> None:
        self.dismiss(e.button.id == "yes")


class QuitDialog(ModalScreen[str]):
    def compose(self) -> ComposeResult:
        with Vertical(classes="dialog"):
            yield Label("Quit the console?", classes="dialog-title")
            yield Static("[b]Relax motors[/b]: every motor switches off. The arm may sag slowly.\n"
                         "[b]Keep holding[/b]: motors stay on and hold their present position.")
            with Horizontal(classes="dialog-buttons"):
                yield Button("Relax motors and quit", variant="primary", id="relax")
                yield Button("Keep holding and quit", id="hold")
                yield Button("Cancel", id="cancel")

    def on_button_pressed(self, e: Button.Pressed) -> None:
        self.dismiss(e.button.id)


# ---- the app ------------------------------------------------------------------------------
class RoboArmConsole(App):
    TITLE = "RoboArm console"
    CSS = """
    Screen { layout: vertical; overflow: hidden; }
    TabbedContent { height: 1fr; }
    TabbedContent ContentSwitcher { height: 1fr; }
    TabPane { height: 1fr; padding: 0 1; }
    #move-body { height: 1fr; }
    .row Button { width: auto; min-width: 5; margin: 0 1 0 0; }
    #movespeed-label, #strength-label { width: auto; }
    .row Select { width: 36; }
    #id-custom { width: 18; }
    .row > Label { height: 3; content-align: left middle; }
    #topbar { height: 3; padding: 0 1; }
    #summary { width: 1fr; content-align: left middle; height: 3; }
    #stop { min-width: 26; }
    #messages { height: 7; border: round $primary; }
    .intro { padding: 0 1 1 1; color: $text-muted; }
    .row { height: auto; margin: 0 0 1 0; }
    .row Label, .row Static { margin: 0 1 0 0; }
    .name { width: 18; text-style: bold; }
    .angle { width: 18; }
    .setlabel { width: 24; }
    .setrow Input { width: 14; }
    .unit { width: 7; }
    .help { width: 1fr; color: $text-muted; }
    .setrow { height: 3; }
    .hidden { display: none; }
    #move-left { width: 34; padding: 0 1; }
    #move-right { width: 1fr; padding: 0 1; }
    #move-status { height: 6; border: round $accent; padding: 0 1; }
    #move-value { width: 20; }
    #overview { height: auto; padding: 1 0 0 0; }
    #spark { height: 4; margin: 0 1; }
    .dialog { width: 72; height: auto; padding: 1 2; border: thick $primary; background: $surface; }
    .dialog-title { text-style: bold; margin: 0 0 1 0; }
    .dialog-buttons { height: auto; margin: 1 0 0 0; }
    .dialog-buttons Button { margin: 0 1 0 0; }
    Confirm, QuitDialog { align: center middle; }
    RadioSet { width: 100%; margin: 0 0 1 0; }
    """
    BINDINGS = [
        Binding("space", "stop_all", "STOP all motors", priority=True),
        Binding("left", "nudge(-1, False)", "Less", show=False),
        Binding("right", "nudge(1, False)", "More", show=False),
        Binding("pagedown", "nudge(-1, True)", "Less (big)", show=False),
        Binding("pageup", "nudge(1, True)", "More (big)", show=False),
        Binding("ctrl+q", "quit", "Quit", priority=True),
        Binding("q", "quit", "Quit"),
    ]

    def __init__(self, arm: Arm):
        super().__init__()
        self.arm = arm
        self.sel = "J1"                          # joint selected on the Move tab
        self.loaded: dict[str, float] = {}       # settings as read from the servo
        self.total_hist: deque[float] = deque([0.0] * 120, maxlen=120)
        self.scan_ids: list[int] = []
        self.quitting = False

    # ---- layout ----
    def compose(self) -> ComposeResult:
        yield Header()
        with Horizontal(id="topbar"):
            yield Static("Connecting…", id="summary")
            yield Button("STOP ALL MOTORS (Space)", variant="error", id="stop")
        with TabbedContent(initial="tab-move"):
            with TabPane("1 · Servo IDs", id="tab-ids"):
                yield from self.compose_ids()
            with TabPane("2 · Centre", id="tab-center"):
                yield from self.compose_center()
            with TabPane("3 · Move", id="tab-move"):
                yield from self.compose_move()
            with TabPane("4 · Readings", id="tab-readings"):
                yield from self.compose_readings()
            with TabPane("5 · Settings", id="tab-settings"):
                yield from self.compose_settings()
        yield RichLog(id="messages", markup=True, wrap=True)
        yield Footer()

    def compose_ids(self) -> ComposeResult:
        with VerticalScroll():
            yield Static(
                "Every servo on the cable needs its own ID number: [b]Base = 1, Shoulder = 2, Elbow = 3, "
                "Gripper = 4[/b]. New servos all come with ID 1, and two servos with the same ID block each "
                "other (neither shows up), so set them up [b]one at a time[/b]:\n"
                "  1. Connect ONE servo to the USB board, with the 6 V power on.\n"
                "  2. Press [b]Scan[/b]. It appears in the list below.\n"
                "  3. Pick its joint and press [b]Give it this ID[/b]. The number is saved inside the servo.\n"
                "  4. Unplug it, put a label on it, and repeat with the next servo.\n"
                "Then chain them from the base up: Base → Shoulder → Elbow → Gripper.", classes="intro")
            with Horizontal(classes="row"):
                yield Button("Scan", variant="primary", id="scan")
                yield Checkbox("Search every ID 0-253 (takes about 10 s)", id="scan-all")
            yield DataTable(id="scan-table", cursor_type="row", zebra_stripes=True)
            with Horizontal(classes="row"):
                yield Label("Give the selected servo the ID for:")
                yield Select([(f"{j.key} {j.name} → ID {j.id}", j.id) for j in JOINTS],
                             value=1, allow_blank=False, id="id-target")
                yield Input(placeholder="or type an ID", type="integer", id="id-custom")
                yield Button("Give it this ID", variant="warning", id="id-apply")

    def compose_center(self) -> ComposeResult:
        with VerticalScroll():
            yield Static(
                "The [b]centre (0°)[/b] is where a joint points [b]straight up[/b]. With every joint at 0° "
                "the arm stands upright, as in the simulator.\n"
                "  • [b]Before fitting the printed parts:[/b] press [b]Move to centre[/b], then attach the "
                "part so that the arm points straight up.\n"
                "  • [b]Already assembled?[/b] Nudge the joint until it points straight up, then press "
                "[b]Save as centre[/b]. The servo remembers it after power-off.\n"
                "  • [b]Have the centre bracket?[/b] Put the arm straight up and fit the bracket: it holds the "
                "base, shoulder and elbow at 0°. Then press [b]Centre ALL[/b]: one press saves all three. "
                "The gripper is not changed.\n"
                "  • [b]Have the calibration dock?[/b] Slide it onto the base, switch the motors off and lay the "
                "arm in it: the gripper servo sits in the fork, facing down. Then press [b]Centre ALL[/b] "
                "[b](in the dock)[/b]: the dock holds the base at +90°, the shoulder at -50° and the elbow at "
                "+130°, whatever tool is on the arm. The gripper is not changed.\n"
                "The nudge buttons switch the motor on. Press [b]Relax[/b] (or Space) to switch it off.",
                classes="intro")
            with Horizontal(classes="row"):
                yield Button("Centre ALL (bracket on)", variant="warning", id="cbracket")
                yield Button("Centre ALL (in the dock)", variant="warning", id="cdock")
            for j in JOINTS:
                with Horizontal(classes="row"):
                    yield Label(f"{j.key} {j.name}", classes="name")
                    yield Static("—", id=f"cangle-{j.key}", classes="angle")
                    yield Button("Move to centre", id=f"cgo-{j.key}", compact=True)
                    for d in (-5, -1, 1, 5):
                        yield Button(f"{d:+d}°", id=f"cnudge-{j.key}-{d + 10}", compact=True)
                    yield Button("Save as centre", variant="warning", id=f"cset-{j.key}", compact=True)
                    yield Button("Relax", id=f"crelax-{j.key}", compact=True)
            yield Button("Move ALL joints to centre", variant="primary", id="cgo-all")
            yield Static(
                "[b]Gripper: closed and open[/b]. The gripper has no 'straight up', so it is set from its two "
                "ends. Its motor stays off: move it by hand.\n"
                "  1. Close it [b]tight[/b], then press [b]Save closed[/b].\n"
                "  2. Open it [b]all the way[/b], then press [b]Save open[/b].\n"
                "The servo then never drives the gripper past these two ends.",
                classes="intro")
            with Horizontal(classes="row"):
                yield Button("Save closed", variant="warning", id="cgrip-closed", compact=True)
                yield Button("Save open", variant="warning", id="cgrip-open", compact=True)

    def compose_move(self) -> ComposeResult:
        with Horizontal(id="move-body"):
            with Vertical(id="move-left"):
                yield Label("[b]Joint[/b]")
                with RadioSet(id="move-joint"):
                    for i, j in enumerate(JOINTS):
                        yield RadioButton(f"{j.key} {j.name}", value=(i == 0))
                yield Label("[b]How to move it[/b]")
                with RadioSet(id="move-mode"):
                    for i, m in enumerate(MODE_ORDER):
                        yield RadioButton(MODE_LABELS[m], value=(i == 0))
                with Horizontal(classes="row"):
                    yield Button("Hold (motor on)", variant="success", id="hold")
                    yield Button("Relax", id="relax")
            with VerticalScroll(id="move-right"):
                yield Static("", id="move-status")
                with Horizontal(classes="row"):
                    yield Button("−10", id="adj-m10", compact=True)
                    yield Button("−1", id="adj-m1", compact=True)
                    yield Button("+1", id="adj-p1", compact=True)
                    yield Button("+10", id="adj-p10", compact=True)
                    yield Input(placeholder="type a value, Enter", type="number", id="move-value")
                    yield Button("Go", variant="primary", id="move-go", compact=True)
                    yield Button("Stop here", id="move-zero", compact=True)
                with Horizontal(classes="row", id="pos-extras"):
                    yield Static("", id="movespeed-label")
                    yield Button("slower", id="ms-down", compact=True)
                    yield Button("faster", id="ms-up", compact=True)
                    yield Static("", id="strength-label")
                    yield Button("weaker", id="st-down", compact=True)
                    yield Button("stronger", id="st-up", compact=True)
                yield Static("", id="move-hint", classes="intro")
                yield Static("", id="overview")

    def compose_readings(self) -> ComposeResult:
        with VerticalScroll():
            yield DataTable(id="readings", cursor_type="none", zebra_stripes=True)
            yield Static("", id="totals")
            yield Label("Total current drawn by the arm (last 6 s):")
            yield Sparkline(list(self.total_hist), id="spark", summary_function=max)
            with Horizontal(classes="row"):
                yield Button("Start recording to a file", id="rec")
                yield Button("Reset peaks", id="peaks")

    def compose_settings(self) -> ComposeResult:
        with VerticalScroll():
            yield Static(
                "These settings are stored inside each servo and stay after power-off. Read them first, "
                "change a value, then press [b]Save to servo[/b]. Stiffness and damping take effect at once.",
                classes="intro")
            with Horizontal(classes="row"):
                yield Select([(f"{j.key} {j.name} (ID {j.id})", j.key) for j in JOINTS], value="J1",
                             allow_blank=False, id="set-joint")
                yield Button("Read from servo", variant="primary", id="set-read")
                yield Checkbox("Show advanced settings", id="set-adv")
            for s in SETTINGS:
                with Horizontal(classes="setrow" + (" advanced hidden" if s.advanced else "")):
                    yield Label(s.label, classes="setlabel")
                    yield Input(id=f"set-{s.key}", type="number", disabled=True)
                    yield Label(s.unit, classes="unit")
                    yield Static(f"{s.help} [dim](factory: {s.factory:g})[/]", classes="help")
            with Horizontal(classes="row"):
                yield Button("Save to servo", variant="warning", id="set-save", disabled=True)
                yield Button("Undo my changes", id="set-revert", disabled=True)
                yield Button("Fill in factory values", id="set-factory", disabled=True)

    # ---- start / stop ----
    def on_mount(self) -> None:
        self.sub_title = self.arm.bus.name
        t = self.query_one("#scan-table", DataTable)
        t.add_columns("ID", "Belongs to", "Angle", "Supply", "Temperature", "Mode")
        r = self.query_one("#readings", DataTable)
        r.add_columns("Joint", "ID", "Motor", "Mode", "Angle", "Speed", "Current", "Effort",
                      "Supply", "Temp", "Health")
        self.say("Welcome! Press [b]Space[/b] at any time to switch every motor off.")
        self.connect_and_poll()

    @work(thread=True, exclusive=True, group="poll")
    def connect_and_poll(self) -> None:
        found = self.arm.connect()
        self.call_from_thread(self.report_connect, found)
        worker = get_current_worker()
        while not worker.is_cancelled and not self.quitting:
            t0 = time.monotonic()
            try:
                events = self.arm.poll()
            except Exception as e:   # a USB unplug must not kill the console
                events = [f"[red]Bus error: {escape(str(e))}[/]"]
                time.sleep(1.0)
            self.call_from_thread(self.refresh_view, events)
            time.sleep(max(0.0, POLL_S - (time.monotonic() - t0)))

    def report_connect(self, found: list[JointState]) -> None:
        if len(found) == len(JOINTS):
            self.say("[green]All four servos answered.[/] Start with tab [b]2 · Centre[/b] if the arm is new.")
        elif found:
            self.say(f"Found {', '.join(s.label for s in found)}. Missing joints are retried every 2 s.")
        else:
            self.say("[yellow]No servo answered on IDs 1-4.[/] Check that the 6 V power is on. New servos "
                     "come with ID 1; if none answers, open tab [b]1 · Servo IDs[/b] and press Scan.")

    def action_quit(self) -> None:
        def done(choice: str | None) -> None:
            if choice in ("relax", "hold"):
                self.quitting = True
                self.workers.cancel_group(self, "poll")
                self.arm.shutdown(relax=(choice == "relax"))
                self.exit()
        self.push_screen(QuitDialog(), done)

    # ---- helpers ----
    def say(self, text: str) -> None:
        self.query_one("#messages", RichLog).write(f"[dim]{time.strftime('%H:%M:%S')}[/] {text}")

    def run_bus(self, fn, *args, then=None) -> None:
        """Run a bus command off the UI thread and report its result in the message box."""
        def job():
            try:
                res = fn(*args)
            except Exception as e:
                res = (False, f"Error: {e}")
            self.call_from_thread(self._finished, res, then)
        self.run_worker(job, thread=True, group="bus")

    def _finished(self, res, then) -> None:
        if isinstance(res, tuple):
            ok, msg = res
            self.say(("[green]" if ok else "[red]") + escape(msg) + "[/]")
        elif isinstance(res, str):
            self.say(escape(res))
        if then:
            then(res)

    def ask(self, title: str, body: str, on_yes, yes: str = "Yes, do it") -> None:
        self.push_screen(Confirm(title, body, yes), lambda ok: ok and on_yes())

    @property
    def st(self) -> JointState:
        return self.arm.state(self.sel)

    def active_tab(self) -> str:
        return self.query_one(TabbedContent).active

    # ---- periodic refresh (UI thread) ----
    def refresh_view(self, events: list[str]) -> None:
        for e in events:
            self.say(e if e.startswith("[") else escape(e))
        states = self.arm.states
        on = [s for s in states if s.online and s.fb]
        total = sum(abs(s.fb.current) for s in on)
        self.total_hist.append(total)
        volt = min((s.fb.volt for s in on), default=None)
        motors = sum(1 for s in on if s.torque)
        rec = "  ·  [red]● recording[/]" if self.arm.rec_path else ""
        self.query_one("#summary", Static).update(
            f"[b]{len(on)} of {len(states)}[/b] servos connected  ·  supply "
            f"[b]{volt:.1f} V[/b]  ·  total current [b]{total / 1000:.2f} A[/b]  ·  motors on: [b]{motors}[/b]{rec}"
            if on else f"[yellow]No servos connected[/]  ·  {escape(self.arm.bus.name)}")
        tab = self.active_tab()
        if tab == "tab-move":
            self.refresh_move()
        elif tab == "tab-center":
            for s in states:
                txt = (f"now [b]{s.angle:+7.1f}°[/b]" + (" [green]on[/]" if s.torque else "")) if s.online and s.fb \
                    else "[red]not connected[/]"
                self.query_one(f"#cangle-{s.joint.key}", Static).update(txt)
        elif tab == "tab-readings":
            self.refresh_readings(on, total)

    def refresh_move(self) -> None:
        st = self.st
        j = st.joint
        if not st.online or not st.fb:
            self.query_one("#move-status", Static).update(
                f"[b]{j.key} {j.name}[/b] ({j.role})\n[red]Not connected[/] (looking for servo ID {st.id}).")
        else:
            f = st.fb
            motor = "[green]ON (holding)[/]" if st.torque else "[dim]off (relaxed)[/]"
            if st.mode == MODE_POSITION:
                target = f"target [b]{st.goal_deg:+.1f}°[/b]"
            elif st.mode == MODE_SPEED:
                target = f"set speed [b]{st.speed_dps:+.1f}°/s[/b]"
            elif st.mode == MODE_CURRENT:
                target = f"set force [b]{st.force_ma:+.0f} mA[/b]"
            else:
                target = "choose how to move it on the left"
            self.query_one("#move-status", Static).update(
                f"[b]{j.key} {j.name}[/b] ({j.role})   motor {motor}   [i]{mode_name(st.mode)}[/i]\n"
                f"Angle now [b]{st.angle:+7.1f}°[/b]     {target}\n"
                f"Speed {st.speed_dps_now:+6.1f}°/s   current {f.current:5.0f} mA   effort {f.load:+5.1f} %   "
                f"{f.temp} °C\nSafe range {j.min_deg:+.0f}° to {j.max_deg:+.0f}°    health: {health(st)}")
        self.query_one("#movespeed-label", Static).update(f"Move speed [b]{st.move_dps:.0f}°/s[/b]")
        self.query_one("#strength-label", Static).update(f"   Strength limit [b]{st.strength_ma:.0f} mA[/b]")
        self.query_one("#pos-extras").display = st.mode in (MODE_POSITION, MODE_SPEED)
        unit, small, big = STEPS.get(st.mode, ("", 1, 10))
        self.query_one("#adj-m10", Button).label = f"−{big}"
        self.query_one("#adj-m1", Button).label = f"−{small}"
        self.query_one("#adj-p1", Button).label = f"+{small}"
        self.query_one("#adj-p10", Button).label = f"+{big}"
        hints = {
            MODE_POSITION: "Type an angle in degrees (0 = upright), or use the buttons / ← → / PgUp PgDn.",
            MODE_SPEED: f"Type a speed in °/s (minus = other way, up to ±{MAX_SPEED_DPS:.0f}). "
                        "The joint stops by itself at the end of its safe range.",
            MODE_CURRENT: "Type a force as motor current in mA (minus = other way). The joint pushes until "
                          "something stops it. It stops by itself at the end of its safe range.",
        }
        self.query_one("#move-hint", Static).update(hints.get(st.mode, ""))
        lines = ["[b]Whole arm[/b]  (● now, ◇ target, ┼ upright)"]
        for s in self.arm.states:
            goal = s.goal_deg if (s.torque and s.mode == MODE_POSITION) else None
            mark = "▶" if s.joint.key == self.sel else " "
            a = s.angle if s.online else None
            val = f"{a:+7.1f}°" if a is not None else "   —   "
            lines.append(f"{mark} {s.joint.key} {s.joint.name:<9} {val} "
                         f"{angle_bar(a, s.joint.min_deg, s.joint.max_deg, goal)}")
        self.query_one("#overview", Static).update("\n".join(lines))

    def refresh_readings(self, on: list[JointState], total: float) -> None:
        t = self.query_one("#readings", DataTable)
        t.clear()
        for s in self.arm.states:
            f = s.fb if s.online else None
            if not f:
                t.add_row(f"{s.joint.key} {s.joint.name}", str(s.id), "—", "—", "—", "—", "—", "—", "—", "—",
                          health(s))
                continue
            t.add_row(f"{s.joint.key} {s.joint.name}", str(s.id), "on" if s.torque else "off",
                      mode_name(s.mode), f"{s.angle:+.1f}°", f"{s.speed_dps_now:+.1f}°/s",
                      f"{f.current:.0f} mA", f"{f.load:+.1f} %", f"{f.volt:.1f} V", f"{f.temp} °C", health(s))
        if on:
            peak = max(s.peak_ma for s in on)
            hottest = max(on, key=lambda s: s.fb.temp)
            self.query_one("#totals", Static).update(
                f"Total current [b]{total / 1000:.2f} A[/b]   ·   highest single-servo peak {peak / 1000:.2f} A   "
                f"·   lowest supply {min(s.fb.volt for s in on):.1f} V   ·   hottest {hottest.label} "
                f"{hottest.fb.temp} °C\n[dim]Effort = how hard the motor is driven (0-100 %). "
                f"Current = what the motor draws from the supply.[/]")
        self.query_one("#spark", Sparkline).data = list(self.total_hist)

    # ---- actions ----
    def action_stop_all(self) -> None:
        self.arm.stop_all()       # straight away, on this thread: it must not wait in a queue
        self.say("[b red]STOP: every motor is switched off.[/]")

    def action_nudge(self, sign: int, big: bool) -> None:
        if self.active_tab() == "tab-move":
            self.adjust(sign, big)

    def adjust(self, sign: int, big: bool) -> None:
        st = self.st
        if st.mode not in STEPS:
            self.say("Choose how to move the joint first (left panel).")
            return
        _, small, large = STEPS[st.mode]
        step = sign * (large if big else small)
        if st.mode == MODE_POSITION:
            self.run_bus(self.arm.go_to, st, st.goal_deg + step)
        elif st.mode == MODE_SPEED:
            self.run_bus(self.arm.set_speed, st, st.speed_dps + step)
        else:
            self.run_bus(self.arm.set_force, st, st.force_ma + step)

    def apply_value(self) -> None:
        inp = self.query_one("#move-value", Input)
        try:
            v = float(inp.value)
        except ValueError:
            self.say("Type a number first.")
            return
        st = self.st
        fn = {MODE_POSITION: self.arm.go_to, MODE_SPEED: self.arm.set_speed,
              MODE_CURRENT: self.arm.set_force}.get(st.mode)
        if fn:
            self.run_bus(fn, st, v)
        inp.value = ""

    def on_input_submitted(self, e: Input.Submitted) -> None:
        if e.input.id == "move-value":
            self.apply_value()

    def on_radio_set_changed(self, e: RadioSet.Changed) -> None:
        if e.radio_set.id == "move-joint":
            self.sel = JOINTS[e.index].key
            st = self.st
            mode_set = self.query_one("#move-mode", RadioSet)
            if st.mode in MODE_ORDER:
                btn = list(mode_set.query(RadioButton))[MODE_ORDER.index(st.mode)]
                with btn.prevent(RadioButton.Changed):
                    btn.value = True
            self.refresh_move()
        elif e.radio_set.id == "move-mode":
            st, mode = self.st, MODE_ORDER[e.index]
            if st.mode == mode or not st.online:
                return
            def done(_):
                self.say(f"{st.label}: [i]{MODE_LABELS[mode]}[/i]. The motor is off; press "
                         f"[b]Hold[/b] to start.")
            self.run_bus(self.arm.set_mode, st, mode, then=done)

    def on_button_pressed(self, e: Button.Pressed) -> None:
        bid = e.button.id or ""
        st = self.st
        if bid == "stop":
            self.action_stop_all()
        # move tab
        elif bid == "hold":
            self.run_bus(self.arm.hold, st, True)
        elif bid == "relax":
            self.run_bus(self.arm.hold, st, False)
        elif bid.startswith("adj-"):
            self.adjust(1 if bid[4] == "p" else -1, bid.endswith("10"))
        elif bid == "move-go":
            self.apply_value()
        elif bid == "move-zero":
            if st.mode == MODE_POSITION and st.angle is not None:
                self.run_bus(self.arm.go_to, st, round(st.angle, 1))
            elif st.mode == MODE_SPEED:
                self.run_bus(self.arm.set_speed, st, 0)
            elif st.mode == MODE_CURRENT:
                self.run_bus(self.arm.set_force, st, 0)
        elif bid in ("ms-down", "ms-up"):
            f = 1.5 if bid == "ms-up" else 1 / 1.5
            self.run_bus(self.arm.set_move_speed, st, round(st.move_dps * f))
        elif bid in ("st-down", "st-up"):
            self.run_bus(self.arm.set_strength, st, st.strength_ma + (100 if bid == "st-up" else -100))
        # centre tab
        elif bid in ("cbracket", "cdock"):
            dock = bid == "cdock"
            sts = [self.arm.state(k) for k in BRACKET_JOINTS]
            missing = [s.label for s in sts if not s.online]
            if missing:
                self.say(f"{', '.join(missing)} not connected: Centre ALL needs the base, shoulder and elbow.")
                return
            now = ", ".join(f"{s.joint.name.lower()} {s.angle:+.1f}°" for s in sts)
            if dock:
                then = ", ".join(f"{s.joint.name.lower()} {DOCK_POSE[s.joint.key]:+.0f}°" for s in sts)
                body = (f"Now: {now}. After saving, this exact position reads {then}.\n"
                        "Only do this with the arm [b]resting in the calibration dock[/b], the gripper servo "
                        "in the fork, facing down.\n")
            else:
                body = (f"Now: {now}. After saving, this exact position becomes 0° for all three.\n"
                        "Only do this with the [b]centre bracket on[/b] and the arm straight up.\n")
            self.ask("Save the centre of the base, shoulder and elbow?",
                     body + "Their motors switch off. The settings are stored inside the servos. "
                     "The gripper is not changed.",
                     lambda: self.run_bus(self.arm.center_all_here, dock), "Centre ALL")
        elif bid in ("cgrip-closed", "cgrip-open"):
            s = self.arm.state("J4")
            if not s.online:
                self.say(f"{s.label} is not connected.")
                return
            if bid == "cgrip-closed":
                self.ask("Save the gripper's closed position?",
                         f"The gripper is at {s.angle:+.1f}° now. Only do this with the gripper [b]closed tight[/b].\n"
                         f"After saving, this position reads {GRIPPER_CLOSED_DEG:+.1f}° (closed, as in the simulator) "
                         "and the servo will not close past it.\n"
                         "Its motor switches off. The settings are stored inside the servo.",
                         lambda: self.run_bus(self.arm.gripper_closed_here), "Save closed")
            else:
                self.ask("Save the gripper's open position?",
                         f"The gripper is at {s.angle:+.1f}° now. Only do this with the gripper [b]open all the "
                         "way[/b], after Save closed.\n"
                         "The servo will not open past it. Its motor switches off. "
                         "The setting is stored inside the servo.",
                         lambda: self.run_bus(self.arm.gripper_open_here), "Save open")
        elif bid == "cgo-all":
            self.ask("Move every joint to its centre?",
                     "All four motors switch on and move slowly to 0°, so the arm stands straight up.\n"
                     "Make sure nothing is in the way: lift the arm out of the dock first.", self.center_all,
                     "Move them")
        elif bid.startswith("cgo-"):
            self.run_bus(self.arm.move_to_center, self.arm.state(bid[4:]))
        elif bid.startswith("cnudge-"):
            key, d = bid.split("-")[1], int(bid.split("-")[2]) - 10
            self.nudge_center(self.arm.state(key), d)
        elif bid.startswith("crelax-"):
            self.run_bus(self.arm.hold, self.arm.state(bid[7:]), False)
        elif bid.startswith("cset-"):
            s = self.arm.state(bid[5:])
            if not s.online:
                self.say(f"{s.label} is not connected.")
                return
            self.ask(f"Save this position as the centre of {s.label}?",
                     f"The joint is at {s.angle:+.1f}° now. After saving, this exact position becomes 0°.\n"
                     f"Only do this when the {s.joint.name.lower()} points [b]straight up[/b].\n"
                     "The setting is stored inside the servo.",
                     lambda: self.run_bus(self.arm.center_here, s), "Save as centre")
        # ids tab
        elif bid == "scan":
            self.scan()
        elif bid == "id-apply":
            self.change_id()
        # readings tab
        elif bid == "rec":
            if self.arm.rec_path:
                path = self.arm.stop_recording()
                e.button.label = "Start recording to a file"
                self.say(f"Recording saved to [b]{escape(path)}[/b].")
            else:
                path = self.arm.start_recording()
                e.button.label = "Stop recording"
                self.say(f"Recording every reading to [b]{escape(path)}[/b] (a CSV file for a spreadsheet).")
        elif bid == "peaks":
            for s in self.arm.states:
                s.peak_ma = 0.0
        # settings tab
        elif bid == "set-read":
            self.read_settings()
        elif bid == "set-revert":
            self.show_settings(self.loaded)
        elif bid == "set-factory":
            self.show_settings({x.key: x.factory for x in SETTINGS})
            self.say("Factory values filled in. Press [b]Save to servo[/b] to write them.")
        elif bid == "set-save":
            self.save_settings()

    def center_all(self) -> None:
        def job():
            return "; ".join(self.arm.move_to_center(s) for s in self.arm.states if s.online) or \
                "No joints connected."
        self.run_bus(job)

    def nudge_center(self, s: JointState, d: int) -> None:
        def job():
            if not s.online or s.angle is None:
                return f"{s.label} is not connected."
            if s.mode != MODE_POSITION or not s.torque:
                self.arm.set_mode(s, MODE_POSITION)
                self.arm.hold(s, True)
            s.move_dps = min(s.move_dps, 20.0)
            return self.arm.go_to(s, s.goal_deg + d)
        self.run_bus(job)

    # ---- IDs ----
    def scan(self) -> None:
        full = self.query_one("#scan-all", Checkbox).value
        top = 253 if full else 20
        self.say(f"Scanning IDs 0-{top}…")

        def job():
            ids = self.arm.scan(top)
            rows = []
            for i in ids:
                f = self.arm.bus.feedback(i)
                mode = self.arm.bus.r1(i, ADDR_MODE)
                rows.append((i, f, mode))
            return rows

        def done(rows):
            t = self.query_one("#scan-table", DataTable)
            t.clear()
            self.scan_ids = [r[0] for r in rows]
            for i, f, mode in rows:
                j = JOINT_BY_ID.get(i)
                t.add_row(str(i), f"{j.key} {j.name}" if j else "[yellow]no joint uses this ID[/]",
                          f"{(j.sign if j else 1) * deg_from_pos(f.pos):+.1f}°" if f else "—", f"{f.volt:.1f} V" if f else "—",
                          f"{f.temp} °C" if f else "—", mode_name(mode))
            if not rows:
                self.say("[yellow]No servo found.[/] Is the 6 V power on? If two servos share an ID, neither "
                         "shows up: connect them one at a time. Try the full search too.")
            else:
                self.say(f"Found servo ID(s): {', '.join(map(str, self.scan_ids))}.")
        self.run_bus(job, then=done)

    def change_id(self) -> None:
        t = self.query_one("#scan-table", DataTable)
        if not self.scan_ids:
            self.say("Press [b]Scan[/b] first, then select a servo in the list.")
            return
        old = self.scan_ids[min(t.cursor_row, len(self.scan_ids) - 1)]
        custom = self.query_one("#id-custom", Input).value.strip()
        new = int(custom) if custom.isdigit() else self.query_one("#id-target", Select).value
        j = JOINT_BY_ID.get(new)
        what = f"the {j.name} ({j.key})" if j else "no arm joint"
        extra = ("\n[yellow]More than one servo is connected. That is fine as long as their IDs differ.[/]"
                 if len(self.scan_ids) > 1 else "")
        self.ask(f"Change servo ID {old} to ID {new}?",
                 f"ID {new} is {what}. The new number is saved inside the servo.{extra}",
                 lambda: self.run_bus(self.arm.change_id, old, new, then=lambda _: self.scan()),
                 "Change the ID")

    # ---- settings ----
    def on_checkbox_changed(self, e: Checkbox.Changed) -> None:
        if e.checkbox.id == "set-adv":
            for row in self.query(".advanced"):
                row.set_class(not e.value, "hidden")

    def on_select_changed(self, e: Select.Changed) -> None:
        if e.select.id == "set-joint":
            self.loaded = {}
            for s in SETTINGS:
                inp = self.query_one(f"#set-{s.key}", Input)
                inp.value, inp.disabled = "", True
            self.query_one("#set-save", Button).disabled = True
            self.query_one("#set-revert", Button).disabled = True
            self.query_one("#set-factory", Button).disabled = True

    def settings_state(self) -> JointState:
        return self.arm.state(self.query_one("#set-joint", Select).value)

    def read_settings(self) -> None:
        s = self.settings_state()

        def done(values):
            if values is None:
                self.say(f"[red]{escape(s.label)} (ID {s.id}) does not answer.[/]")
                return
            self.loaded = values
            self.show_settings(values)
            self.query_one("#set-save", Button).disabled = False
            self.query_one("#set-revert", Button).disabled = False
            self.query_one("#set-factory", Button).disabled = False
            self.say(f"Read the settings of {s.label} (ID {s.id}).")
        self.run_bus(self.arm.read_settings, s.id, then=done)

    def show_settings(self, values: dict[str, float]) -> None:
        for s in SETTINGS:
            inp = self.query_one(f"#set-{s.key}", Input)
            v = values.get(s.key)
            inp.value = "" if v is None else (f"{v:.{s.decimals}f}" if s.decimals else f"{v:.0f}")
            inp.disabled = v is None

    def save_settings(self) -> None:
        s = self.settings_state()
        changes = {}
        for setting in SETTINGS:
            txt = self.query_one(f"#set-{setting.key}", Input).value.strip()
            try:
                v = float(txt)
            except ValueError:
                self.say(f"[red]{setting.label}: '{escape(txt)}' is not a number.[/]")
                return
            if abs(v - self.loaded.get(setting.key, v)) > 1e-6:
                changes[setting.key] = v
        if not changes:
            self.say("Nothing changed.")
            return
        lines = "\n".join(f"  {SETTINGS[[x.key for x in SETTINGS].index(k)].label}: "
                          f"{self.loaded[k]:g} → [b]{v:g}[/b]" for k, v in changes.items())
        self.ask(f"Save to {s.label} (ID {s.id})?", lines,
                 lambda: self.run_bus(self.arm.write_settings, s.id, changes, then=lambda _: self.read_settings()),
                 "Save")


# ---- command line ---------------------------------------------------------------------------
def check(arm: Arm) -> None:
    """Print what is on the bus. Reads only: nothing is written to the servos."""
    bus = arm.bus
    print(f"Bus: {bus.name}")
    ids = arm.scan(20)
    print(f"Servos answering on IDs 0-20: {ids or 'none'}")
    if not ids:
        print("  Check the 6 V power. Servos sharing an ID hide each other: connect them one at a time.")
    for i in ids:
        f = bus.feedback(i)
        j = JOINT_BY_ID.get(i)
        settings = arm.read_settings(i) or {}
        ver = bus.read(i, 0, 5)
        print(f"\nID {i}  ({f'{j.key} {j.name}' if j else 'not an arm joint ID'})")
        if ver:
            print(f"  firmware {ver[0]}.{ver[1]}, servo version {ver[3]}.{ver[4]}")
        print(f"  mode: {mode_name(bus.r1(i, ADDR_MODE))}   motor: {'ON' if bus.r1(i, ADDR_TORQUE) else 'off'}")
        if f:
            probs = ", ".join(status_problems(f.status)) or "none"
            print(f"  angle {(j.sign if j else 1) * deg_from_pos(f.pos):+.1f} deg (raw {f.pos})   supply {f.volt:.1f} V   "
                  f"temp {f.temp} C   current {f.current:.0f} mA   problems: {probs}")
        print(f"  position offset register (raw): {bus.r2(i, ADDR_OFFSET)}")
        for s in SETTINGS:
            if s.key in settings:
                print(f"  {s.label:<24} {settings[s.key]:>8g} {s.unit}")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port of the URT-2 board (found automatically if left out)")
    ap.add_argument("--baud", type=int, default=1_000_000, help="bus speed (servo default 1000000)")
    ap.add_argument("--demo", action="store_true", help="use a simulated arm instead of the real one")
    ap.add_argument("--check", action="store_true", help="print what is on the bus and exit (read only)")
    a = ap.parse_args()

    if a.demo:
        transport = SimTransport()
    else:
        port = a.port or find_urt2_port()
        if not port:
            sys.exit("Could not find the URT-2 USB board. Plug it in, or name the port with --port.\n"
                     "To explore the console without hardware, run it with --demo.")
        try:
            transport = SerialTransport(port, a.baud)
        except (ConnectionError, OSError) as e:
            hint = ("\nOn Linux your user must be in the 'dialout' group: sudo usermod -aG dialout $USER "
                    "(then log out and back in)." if sys.platform.startswith("linux") else "")
            sys.exit(f"Could not open the USB board: {e}{hint}")
    arm = Arm(Bus(transport))
    try:
        if a.check:
            check(arm)
        else:
            RoboArmConsole(arm).run()
    finally:
        arm.bus.close()


if __name__ == "__main__":
    main()
