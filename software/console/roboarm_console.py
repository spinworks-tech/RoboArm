#!/usr/bin/env python3
"""RoboArm console: set up, centre, move and monitor the arm's HD1910M servos over USB.

    python roboarm_console.py            # find the URT-2 USB board and open the console
    python roboarm_console.py --demo     # try it with a simulated arm, no hardware needed
    python roboarm_console.py --check    # print what is on the bus and exit (changes nothing)
    python roboarm_console.py --port /dev/ttyACM1   (Windows: --port COM5)
"""
from __future__ import annotations

import argparse
import os
import sys
import time
from collections import deque

from rich.markup import escape
from textual import work
from textual.app import App, ComposeResult
from textual.binding import Binding
from textual.containers import Horizontal, Vertical, VerticalScroll
from textual.css.query import NoMatches
from textual.screen import ModalScreen
from textual.widgets import (
    Button, Checkbox, DataTable, Footer, Header, Input, Label, RadioButton, RadioSet, RichLog, Select,
    Sparkline, Static, TabbedContent, TabPane,
)
from textual.worker import get_current_worker

from arm import (
    DOCK_JOINTS, GRIPPER_CLOSED_DEG, JOINTS, MAX_SPEED_DPS, MODE_LABELS, PROFILE_PATH, SEQUENCE_PATH, SETTINGS,
    TEACH_MAX_DPS, TEACH_MIN_DPS, Arm, JointState, TeachSequence, check_profile, default_profile, deg_from_pos,
    profile_changes, read_profile_file, read_sequence_file, waypoint_problems, write_profile_file,
)
from hd1910 import (
    ADDR_MODE, ADDR_OFFSET, ADDR_TORQUE, MODE_CURRENT, MODE_POSITION, MODE_SPEED, Bus, SerialTransport,
    SimTransport, find_urt2_port, status_problems,
)
import sysid

POLL_S = 0.05
GRIP_WORDS = {None: "leave it", "open": "Open it", "close": "Close it", "grab": "Grab (gentle)", "to": "Open to"}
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


def range_text(st: JointState) -> str:
    """The joint's range in words: the gripper from its two ends, the others with their limits."""
    if st.joint.key == "J4":
        how = "from its calibration" if st.range else "not calibrated yet: Centre tab"
        return f"Range: open {st.min_deg:+.0f}° … closed {st.max_deg:+.0f}° ({how})"
    how = " (narrowed in Settings)" if st.range else ""
    return f"Allowed range {st.min_deg:+.0f}° to {st.max_deg:+.0f}°{how}"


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
    .row Input.dock { width: 10; }
    #prof-path, #teach-path { width: 40; }
    #teach-now { width: 1fr; height: 3; content-align: left middle; }
    #teach-table { height: auto; max-height: 14; margin: 0 0 1 0; }
    #teach-status { height: 3; border: round $accent; padding: 0 1; margin: 0 0 1 0; }
    #id-custom { width: 18; }
    .row > Label { height: 3; content-align: left middle; }
    #topbar { height: 3; padding: 0 1; }
    #summary { width: 1fr; content-align: left middle; height: 3; }
    #stop { min-width: 26; }
    #messages { height: 7; border: round $primary; }
    #meas-steps { height: auto; margin: 0 0 1 0; }
    #meas-text { height: auto; border: round $accent; padding: 0 1; margin: 0 0 1 0; }
    #meas-status { height: 3; border: round $primary; padding: 0 1; margin: 0 0 1 0; }
    #meas-result { height: auto; padding: 0 1; margin: 0 0 1 0; }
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

    def __init__(self, arm: Arm, profile_note: str = "", sequence_path: str | None = SEQUENCE_PATH,
                 measure_dir: str = sysid.USER_LOG_DIR, result_path: str = sysid.RESULT_PATH,
                 measure_args: list[str] | None = None):
        super().__init__()
        # the Measure tab: where its logs and result are kept, and extra sysid.py options (the tests: faster)
        self.measure_dir, self.result_path, self.measure_args = measure_dir, result_path, measure_args or []
        self.meas_step = 0                      # 0 get ready, 1 shoulder, 2 elbow, 3 result
        self.meas_running = False
        self.meas_tester: list = []             # the running test's Tester, for its status line
        self.meas_logs: list[str] = []          # logs measured since the console started
        self.meas_last: dict = {}               # per joint: the last run's outcome (sysid.measure's dict)
        self.meas_result: dict | None = None
        self.arm = arm
        self.profile_note = profile_note         # where the profile in use came from, said at start
        self.profile_source = "the profile kept on this computer" if profile_note.startswith("Using") else ""
        self.sel = "J1"                          # joint selected on the Move tab
        self.loaded: dict[str, float] = {}       # settings as read from the servo
        self.total_hist: deque[float] = deque([0.0] * 120, maxlen=120)
        self.scan_ids: list[int] = []
        self.quitting = False
        # the Teach tab's sequence, kept on this computer (sequence_path; None: not kept)
        self.sequence_path = sequence_path
        self.seq = TeachSequence()
        if sequence_path and os.path.exists(sequence_path):
            self.seq = read_sequence_file(sequence_path)[0] or TeachSequence()
        self.last_loop: bool | None = None      # how the last Play was started, for Restart
        self.teach_marks: list[str] = []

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
            with TabPane("6 · Teach", id="tab-teach"):
                yield from self.compose_teach()
            with TabPane("7 · Measure", id="tab-measure"):
                yield from self.compose_measure()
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
                "[b]0°[/b] is where a joint points [b]straight up[/b]: with every joint at 0° the arm stands "
                "upright, as in the simulator. [b]Calibrating[/b] tells each servo where its 0° is. It does not "
                "move the arm, and the servos remember it after power-off. Pick one way:\n"
                "  • [b]With the calibration dock:[/b] slide it onto the base, switch the motors off and lay the "
                "arm in it, the gripper servo in the fork, facing down. Press [b]Calibrate in the dock[/b]: the "
                "servos learn the dock's angles (see Settings, arm profile).\n"
                "  • [b]One joint at a time:[/b] nudge the joint until it points straight up, then press "
                "[b]Save this as 0°[/b].\n"
                "  • [b]Before fitting the printed parts:[/b] press [b]Go to 0°[/b], then attach the part so "
                "that it points straight up.\n"
                "[b]To check:[/b] take the arm out of the dock and press [b]Stand the arm "
                "straight up[/b]. It should stand upright and match the simulator. The gripper is set further "
                "down, from its two ends.\n"
                "The nudge buttons switch the motor on. Press [b]Relax[/b] (or Space) to switch it off.",
                classes="intro")
            with Horizontal(classes="row"):
                yield Button("Calibrate in the dock", variant="warning", id="cdock")
            for j in JOINTS:
                with Horizontal(classes="row"):
                    yield Label(f"{j.key} {j.name}", classes="name")
                    yield Static("—", id=f"cangle-{j.key}", classes="angle")
                    yield Button("Go to 0°", id=f"cgo-{j.key}", compact=True)
                    for d in (-5, -1, 1, 5):
                        yield Button(f"{d:+d}°", id=f"cnudge-{j.key}-{d + 10}", compact=True)
                    yield Button("Save this as 0°", variant="warning", id=f"cset-{j.key}", compact=True)
                    yield Button("Relax", id=f"crelax-{j.key}", compact=True)
            yield Button("Stand the arm straight up (all joints to 0°)", variant="primary", id="cgo-all")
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
            yield Static(
                "[b]Gripper: how hard it closes[/b]. A grab closes gently until it touches the object. If the "
                "gripper's rails are stiff, a gentle close gets stuck on the way and the console thinks it holds "
                "something. [b]Measure closing[/b] finds how much current your gripper needs to close smoothly "
                "(about a minute, with the gripper [b]empty[/b]). Do it again after changing the rails.",
                classes="intro")
            with Horizontal(classes="row"):
                yield Button("Measure closing", id="cgrip-measure", compact=True)
                yield Static("", id="cgrip-close-info")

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
                with Horizontal(classes="row"):
                    yield Static("Limits (short cable?): ", classes="limlabel")
                    yield Button("Lowest = here", variant="warning", id="lim-lo", compact=True)
                    yield Button("Highest = here", variant="warning", id="lim-hi", compact=True)
                    yield Button("No limits", id="lim-clear", compact=True)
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
            yield Static(
                "[b]Arm profile[/b]: what the console knows about this arm besides what the servos store: "
                "which way each joint turns, and the dock's angles. It is kept on this computer, so a new "
                "version of the console keeps it. [b]Save to file[/b] keeps a copy, together with each "
                "servo's calibration (centre, gripper ends and settings), to load again later or on "
                "another computer.",
                classes="intro")
            yield Static("", id="prof-source")
            for j in JOINTS:
                with Horizontal(classes="row"):
                    yield Label(f"{j.key} {j.name}", classes="name")
                    yield Select([("turns the same way as the simulator", 1), ("turns the other way", -1)],
                                 value=j.sign, allow_blank=False, id=f"prof-sign-{j.key}")
            with Horizontal(classes="row"):
                yield Label("Dock angles", classes="name")
                for j in JOINTS:
                    if j.key in DOCK_JOINTS:
                        yield Label(j.name.lower())
                        yield Input(id=f"prof-dock-{j.key}", type="number", classes="dock")
            with Horizontal(classes="row"):
                yield Button("Use these values", variant="warning", id="prof-apply")
                yield Button("Back to the built-in values", id="prof-default")
            with Horizontal(classes="row"):
                yield Label("File", classes="name")
                yield Input(value="~/roboarm_profile.json", id="prof-path")
                yield Button("Save to file", variant="primary", id="prof-save")
                yield Button("Load from file", variant="warning", id="prof-load")

    def compose_teach(self) -> ComposeResult:
        with VerticalScroll():
            yield Static(
                "Teach the arm a sequence of poses ([b]waypoints[/b]), then play it back. Move the arm by hand "
                "with the motors off, or with tab 3, and press [b]Add this pose[/b] at each step. Playing moves "
                "every joint together, smoothly, from one waypoint to the next. Before playing, the arm goes "
                "[b]slowly[/b] to waypoint 1. [b]Stop[/b] keeps every joint holding; [b]STOP[/b] (Space) switches "
                "every motor off, so the arm drops. A waypoint outside a joint's allowed range is marked [red]![/] "
                "and the sequence won't play.", classes="intro")
            with Horizontal(classes="row"):
                yield Static("", id="teach-now")
                yield Button("Add this pose", variant="primary", id="teach-add")
            yield DataTable(id="teach-table", cursor_type="row", zebra_stripes=True)
            yield Static("", id="teach-grip-note", classes="intro")
            with Horizontal(classes="row"):
                yield Label("Selected waypoint:")
                yield Button("↑ Up", id="teach-up", compact=True)
                yield Button("↓ Down", id="teach-down", compact=True)
                yield Button("Replace with the pose now", id="teach-replace", compact=True)
                yield Button("Go here (slowly)", id="teach-goto", compact=True)
                yield Button("Gripper here: change", id="teach-grip", compact=True)
                yield Button("Opening = now", id="teach-open-now", compact=True)
                yield Button("Opening −5°", id="teach-open-down", compact=True)
                yield Button("Opening +5°", id="teach-open-up", compact=True)
                yield Button("Wait −0.5 s", id="teach-wait-down", compact=True)
                yield Button("Wait +0.5 s", id="teach-wait-up", compact=True)
                yield Button("Remove", id="teach-remove", compact=True)
            with Horizontal(classes="row"):
                yield Button("▶ Play once", variant="success", id="teach-play")
                yield Button("⟳ Play in a loop", id="teach-loop")
                yield Button("■ Stop (joints hold)", id="teach-stop")
                yield Button("↺ Restart", id="teach-restart")
                yield Static("", id="teach-speed")
                yield Button("slower", id="teach-slower", compact=True)
                yield Button("faster", id="teach-faster", compact=True)
            yield Static("Not playing.", id="teach-status")
            with Horizontal(classes="row"):
                yield Label("Grab at the selected waypoint:")
                yield Button("Squeeze (try it)", id="teach-squeeze", compact=True)
                yield Button("gentler", id="teach-grab-down", compact=True)
                yield Button("firmer", id="teach-grab-up", compact=True)
                yield Button("Open the gripper", id="teach-release", compact=True)
                yield Static("", id="teach-grab")
            with Horizontal(classes="row"):
                yield Label("File", classes="name")
                yield Input(value="~/roboarm_sequence.json", id="teach-path")
                yield Button("Save sequence to file", variant="primary", id="teach-save")
                yield Button("Load from file", id="teach-load")
                yield Button("Remove all", id="teach-clear")

    def compose_measure(self) -> ComposeResult:
        with VerticalScroll():
            yield Static(
                "Measure how strong your [b]shoulder[/b] and [b]elbow[/b] motors really are, and how much their gears "
                "hold back, so the simulator can behave like [i]your[/i] arm. It takes about 15 minutes. The arm "
                "moves slowly, a few degrees at a time, and only ever downwards. Keep a hand close under the forearm "
                "(not touching) while it runs. [b]STOP[/b] (Space) switches every motor off at once: the arm drops, "
                "so be ready to catch it. The base is not measured.", classes="intro")
            yield Static("", id="meas-steps")
            yield Static("", id="meas-pose")
            yield Static("", id="meas-text")
            with Horizontal(classes="row"):
                yield Button("Check the arm", id="meas-check")
                yield Button("Relax shoulder and elbow", id="meas-relax")
                yield Button("▶ Start", variant="success", id="meas-start")
                yield Button("Carry on", id="meas-carry", classes="hidden")
                yield Button("← Back", id="meas-back")
                yield Button("Next step →", variant="primary", id="meas-next")
            yield Static("Not measuring.", id="meas-status")
            yield Static("", id="meas-result")
            with Horizontal(classes="row"):
                yield Button("Save the result", variant="primary", id="meas-save")
                yield Static("", id="meas-saved")

    # ---- start / stop ----
    def on_mount(self) -> None:
        self.sub_title = self.arm.bus.name
        t = self.query_one("#scan-table", DataTable)
        t.add_columns("ID", "Belongs to", "Angle", "Supply", "Temperature", "Mode")
        r = self.query_one("#readings", DataTable)
        r.add_columns("Joint", "ID", "Motor", "Mode", "Angle", "Speed", "Current", "Effort",
                      "Supply", "Temp", "Health")
        tt = self.query_one("#teach-table", DataTable)
        tt.add_column("#", key="n")
        for j in JOINTS:
            tt.add_column(j.name, key=j.key)
        tt.add_column("Gripper here", key="grip")
        tt.add_column("Wait", key="wait")
        self.render_teach()
        self.say("Welcome! Press [b]Space[/b] at any time to switch every motor off.")
        if self.profile_note:
            self.say(escape(self.profile_note))
        self.show_profile()
        self.connect_and_poll()

    @work(thread=True, exclusive=True, group="poll")
    def connect_and_poll(self) -> None:
        found = self.arm.connect()
        self.call_from_thread(self.report_connect, found)
        worker = get_current_worker()
        while not worker.is_cancelled and not self.quitting:
            t0 = time.monotonic()
            if self.meas_running:            # the measurement reads the servos itself (it must see every warning)
                self.call_from_thread(self.refresh_view, [])
                time.sleep(POLL_S)
                continue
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
                if self.meas_running and choice == "relax":
                    self.arm.stop_all()          # the measurement ends without switching anything back on
                self.quitting = True
                self.workers.cancel_group(self, "poll")
                self.arm.shutdown(relax=(choice == "relax"))
                self.exit()
        self.push_screen(QuitDialog(), done)

    # ---- the arm profile ----
    def show_profile(self, source: str | None = None) -> None:
        if source is not None:
            self.profile_source = source
        p = self.arm.profile
        for j in JOINTS:
            self.query_one(f"#prof-sign-{j.key}", Select).value = p["joints"][j.key]["sign"]
            if j.key in p["dock_pose"]:
                self.query_one(f"#prof-dock-{j.key}", Input).value = f"{p['dock_pose'][j.key]:g}"
        src = getattr(self, "profile_source", "")
        self.query_one("#prof-source", Static).update(f"In use: [b]{escape(src or 'the built-in values')}[/b]")

    def profile_from_screen(self) -> None:
        p = default_profile()
        p["gripper_close_ma"] = self.arm.profile.get("gripper_close_ma")   # measured, not on this screen
        for j in JOINTS:
            p["joints"][j.key]["sign"] = self.query_one(f"#prof-sign-{j.key}", Select).value
            if j.key in p["dock_pose"]:
                try:
                    p["dock_pose"][j.key] = float(self.query_one(f"#prof-dock-{j.key}", Input).value)
                except ValueError:
                    self.say(f"[red]Dock angle of the {j.name.lower()}: type a number.[/]")
                    return
        self.use_profile(p, "values set on this screen")

    def use_profile(self, p: dict, source: str, forget: bool = False) -> None:
        """Ask, then use a profile (keeping it on this computer), then offer to put back the servos' copy."""
        clean, why = check_profile(p)
        if clean is None:
            self.say(f"[red]{escape(why)}[/]")
            return
        changes = profile_changes(self.arm.profile, clean)
        servos = clean.get("servos")
        if not changes and not servos:
            self.say("Nothing to change: these are the values in use.")
            return

        def go():
            ok, msg = self.arm.apply_profile(clean)
            self.say(("[green]" if ok else "[red]") + escape(msg) + "[/]")
            if not ok:
                return
            try:
                if forget:
                    if os.path.exists(PROFILE_PATH):
                        os.remove(PROFILE_PATH)
                else:
                    write_profile_file(PROFILE_PATH, self.arm.profile)
            except OSError as e:
                self.say(f"[yellow]In use, but it could not be kept on this computer: {escape(str(e))}[/]")
            self.show_profile(source)
            if servos:
                self.offer_servo_restore(clean)

        if not changes:
            go()
            return
        self.ask("Use this arm profile?",
                 "It changes:\n  • " + "\n  • ".join(escape(c) for c in changes) + "\n"
                 "A joint whose direction changes switches its motor off. Nothing is written to the servos.",
                 go, "Use it")

    def offer_servo_restore(self, p: dict) -> None:
        def ask_settings(changes):
            if not changes:
                self.say("The servos already hold the settings in the file.")
                ask_centres()
                return
            self.ask("Put back the servos' settings from the file?",
                     "  • " + "\n  • ".join(escape(c) for c in changes[:14])
                     + ("\n  …" if len(changes) > 14 else "")
                     + "\nThe centres are not changed. The motors of these joints switch off. "
                     "The settings are stored inside the servos.",
                     lambda: self.run_bus(self.arm.restore_servos, p, False, then=lambda _: ask_centres()),
                     "Put them back")

        def ask_centres():
            def got(changes):
                if changes:
                    self.ask("Also put back the centres from the file?",
                             "Only if these are [b]the same servos[/b] as when the file was saved: a replaced "
                             "servo needs to be calibrated again instead.\n  • "
                             + "\n  • ".join(escape(c) for c in changes),
                             lambda: self.run_bus(self.arm.restore_servos, p, True), "Put back the centres")
            self.run_bus(lambda: [c for c in self.arm.servo_changes(p, True) if c.endswith("centre")],
                         then=got)

        self.run_bus(self.arm.servo_changes, p, then=ask_settings)

    # ---- helpers ----
    def say(self, text: str) -> None:
        self.query_one("#messages", RichLog).write(f"[dim]{time.strftime('%H:%M:%S')}[/] {text}")

    def run_bus(self, fn, *args, then=None) -> None:
        """Run a bus command off the UI thread and report its result in the message box."""
        if self.meas_running:
            self.say("[yellow]A measurement is running (tab 7): wait until it ends, or press STOP.[/]")
            return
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
        try:
            self._refresh_view(events)
        except NoMatches:       # a reading that arrives while the console closes: its widgets are gone
            if not self.quitting and self.is_running and self.screen.query("#summary"):
                raise

    def _refresh_view(self, events: list[str]) -> None:
        for e in events:
            self.say(e if e.startswith("[") else escape(e))
        if self.arm.profile_changed:            # the arm measured something for the profile: keep it
            self.arm.profile_changed = False
            try:
                write_profile_file(PROFILE_PATH, self.arm.profile)
                self.profile_source = "measured on this arm, kept on this computer"
            except OSError as e:
                self.say(f"[yellow]Measured, but it could not be kept on this computer: {escape(str(e))}[/]")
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
            close = self.arm.profile.get("gripper_close_ma")
            self.query_one("#cgrip-close-info", Static).update(
                "[b green]● measuring…[/]" if self.arm.gmeas_on else
                f"Closes with [b]{close:.0f} mA[/b] (measured)" if close else
                "[yellow]Not measured yet: grabs close with 150 mA[/]")
            self.query_one("#cgrip-measure", Button).disabled = self.arm.gmeas_on
        elif tab == "tab-readings":
            self.refresh_readings(on, total)
        elif tab == "tab-teach":
            self.refresh_teach()
        elif tab == "tab-measure":
            self.refresh_measure()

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
                f"{f.temp} °C\n{range_text(st)}    health: {health(st)}")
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
        hint = escape(hints.get(st.mode, ""))
        if st.online and st.stuck:
            hint = (f"[b yellow]It can't reach {st.goal_deg:+.1f}°: it is pushing as hard as it is allowed "
                    f"({st.strength_ma:.0f} mA). Press stronger, or check that nothing is in its way.[/]")
        self.query_one("#move-hint", Static).update(hint)
        lines = ["[b]Whole arm[/b]  (● now, ◇ target, ┼ upright)"]
        for s in self.arm.states:
            goal = s.goal_deg if (s.torque and s.mode == MODE_POSITION) else None
            mark = "▶" if s.joint.key == self.sel else " "
            a = s.angle if s.online else None
            val = f"{a:+7.1f}°" if a is not None else "   —   "
            lines.append(f"{mark} {s.joint.key} {s.joint.name:<9} {val} "
                         f"{angle_bar(a, s.min_deg, s.max_deg, goal)}")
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
        elif bid.startswith("teach-"):
            self.on_teach_button(bid)
        elif bid.startswith("meas-"):
            self.on_measure_button(bid)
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
        # limits (move tab)
        elif bid in ("lim-lo", "lim-hi", "lim-clear"):
            st = self.st
            j = st.joint
            if j.key == "J4":
                self.say("The gripper's two ends are set on the Centre tab: Save closed, then Save open.")
                return
            if not st.online or st.angle is None:
                self.say(f"{st.label} is not connected.")
                return
            here = round(st.angle, 1)
            lo, hi = st.min_deg, st.max_deg
            if bid == "lim-lo":
                lo = here
            elif bid == "lim-hi":
                hi = here
            else:
                lo, hi = j.min_deg, j.max_deg
            body = (f"{st.label} may move over its full safe range again, {j.min_deg:+.0f}° to {j.max_deg:+.0f}°.\n"
                    if bid == "lim-clear" else
                    f"{st.label} will only move between {max(lo, j.min_deg):+.1f}° and {min(hi, j.max_deg):+.1f}°. "
                    f"It is at {here:+.1f}° now.\n")
            self.ask(f"Remove the limits of the {j.name.lower()}?" if bid == "lim-clear" else f"Limit the {j.name.lower()}?",
                     body + "The console and the servo both keep to it. The setting is stored inside the servo. "
                     "To type exact angles, use Settings: Lowest / Highest angle allowed.",
                     lambda: self.run_bus(self.arm.set_limits, st, lo, hi), "Save")
        # centre tab
        elif bid == "cdock":
            sts = [self.arm.state(k) for k in DOCK_JOINTS]
            missing = [s.label for s in sts if not s.online]
            if missing:
                self.say(f"{', '.join(missing)} not connected: calibrating needs the base, shoulder and elbow.")
                return
            now = ", ".join(f"{s.joint.name.lower()} {s.angle:+.1f}°" for s in sts)
            then = ", ".join(f"{s.joint.name.lower()} {self.arm.dock_pose[s.joint.key]:+.0f}°" for s in sts)
            body = (f"Now: {now}. After saving, this exact position reads {then}.\n"
                    "Only do this with the arm [b]resting in the calibration dock[/b], the gripper servo "
                    "in the fork, facing down.\n")
            self.ask("Calibrate in the dock?",
                     body + "The arm does not move: their motors switch off. The settings are stored inside "
                     "the servos. The gripper is not changed.",
                     lambda: self.run_bus(self.arm.center_all_here), "Calibrate")
        elif bid == "cgrip-measure":
            self.ask("Measure how hard the gripper closes?",
                     "Take everything out of the gripper first.\n"
                     "Its motor switches on. The gripper opens, then closes slowly, a little harder each time, until "
                     "it closes smoothly: about a minute. It ends open, holding.\n"
                     "Nothing is stored in the servo: the result is kept in the arm profile.",
                     lambda: self.run_bus(self.arm.measure_grip_close), "Measure")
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
                     lambda: self.run_bus(self.arm.center_here, s), "Save as 0°")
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
        # arm profile
        elif bid == "prof-apply":
            self.profile_from_screen()
        elif bid == "prof-default":
            self.use_profile(default_profile(), "the built-in values", forget=True)
        elif bid == "prof-save":
            path = os.path.expanduser(self.query_one("#prof-path", Input).value.strip())

            def save():
                write_profile_file(path, self.arm.export_profile())
                return True, f"Saved the arm profile and the servos' calibration to {path}."
            self.run_bus(save)
        elif bid == "prof-load":
            path = os.path.expanduser(self.query_one("#prof-path", Input).value.strip())
            p, why = read_profile_file(path)
            if p is None:
                self.say(f"[red]{escape(why)}[/]")
            else:
                self.use_profile(p, os.path.basename(path))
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
                          f"{(self.arm.state(j.key).joint.sign if j else 1) * deg_from_pos(f.pos):+.1f}°" if f else "—", f"{f.volt:.1f} V" if f else "—",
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


    # ---- teach ----
    def teach_row(self) -> int | None:
        if not len(self.seq):
            return None
        return min(self.query_one("#teach-table", DataTable).cursor_row, len(self.seq) - 1)

    def render_teach(self, select: int | None = None) -> None:
        """Rebuild the list of waypoints (after a change), and keep the sequence on this computer."""
        if self.sequence_path:
            try:
                write_profile_file(self.sequence_path, self.seq.to_file())
            except OSError as e:
                self.say(f"[yellow]The sequence could not be kept on this computer: {escape(str(e))}[/]")
        t = self.query_one("#teach-table", DataTable)
        row = t.cursor_row if select is None else select
        t.clear()
        grips = self.seq.uses_gripper_actions
        for i, w in enumerate(self.seq.waypoints):
            cells = [f"{w['deg'][j.key]:+.1f}°" for j in JOINTS]
            if grips and w["gripper"] != "to":
                cells[3] = f"[dim]{cells[3]}[/]"
            grip = GRIP_WORDS[w["gripper"]] + (f" {w['deg']['J4']:+.0f}°" if w["gripper"] == "to" else
                                               f" {w['grab_ma']:.0f} mA" if w["gripper"] == "grab" else "")
            t.add_row(str(i + 1), *cells, grip, f"{w['pause_s']:g} s", key=str(i))
        if len(self.seq):
            t.move_cursor(row=max(0, min(row, len(self.seq) - 1)))
        self.teach_marks = [""] * len(self.seq)
        self.query_one("#teach-grip-note", Static).update(
            "Some waypoints set the gripper, so the gripper moves only there: the gripper angles in the list "
            "(greyed out) are not used. Open it / Close it: all the way. Grab: it closes gently until it touches the "
            "object, then squeezes with the waypoint's strength, only a little further, wherever the object sits: hold the object in the "
            "gripper, press Squeeze (try it), then gentler / firmer until it holds firmly without crushing it. Open to: the opening set with the Opening buttons." if grips else
            "" if len(self.seq) else "No waypoints yet. Put the arm in its first pose and press Add this pose.")
        self.query_one("#teach-speed", Static).update(f"  Speed: up to [b]{self.seq.speed_dps:.0f}°/s[/b]")
        self.refresh_teach()

    def refresh_teach(self) -> None:
        arm = self.arm
        self.query_one("#teach-now", Static).update(
            "[b]Pose now:[/b] " + "  ·  ".join(
                f"{s.joint.name} {s.angle:+.1f}°" if s.online and s.fb else f"{s.joint.name} —" for s in arm.states))
        on = arm.play_on
        self.query_one("#teach-status", Static).update(("[b green]● " if on else "[dim]● [/][b]") + arm.play_status() + "[/]")
        i = self.teach_row()
        ma = f"strength {self.seq.waypoints[i]['grab_ma']:.0f} mA" if i is not None else ""
        st = arm.grip_status()
        self.query_one("#teach-grab", Static).update(f"  {ma}" + (f"  ·  [b green]{escape(st)}[/]" if st else ""))
        bad = {int(p.split()[1].rstrip(":")) - 1 for p in waypoint_problems(self.seq.waypoints, arm.ranges())}
        t = self.query_one("#teach-table", DataTable)
        for i in range(len(self.seq)):
            mark = ("▶ " if i == arm.play_index else "") + str(i + 1) + (" [red]![/]" if i in bad else "")
            if i < len(self.teach_marks) and self.teach_marks[i] != mark:
                t.update_cell(str(i), "n", mark)
                self.teach_marks[i] = mark

    def teach_add(self, replace: int | None = None) -> None:
        pose, why = self.arm.pose_now()
        if pose is None:
            self.say(f"[yellow]{escape(why if replace is None else why.replace('Not added', 'Not replaced'))}[/]")
            return
        if replace is not None:
            self.seq.replace(replace, pose)
            self.say(f"Waypoint {replace + 1} is now the pose the arm is in.")
            self.render_teach()
            return
        try:
            i = self.seq.add(pose)
        except ValueError as e:
            self.say(f"[yellow]{escape(str(e))}[/]")
            return
        self.say("[green]Waypoint {} added:[/] {}.".format(
            i + 1, ", ".join(f"{j.name.lower()} {pose[j.key]:+.1f}°" for j in JOINTS)))
        self.render_teach(select=i)

    def teach_play(self, loop: bool, ask: bool = True) -> None:
        if not len(self.seq):
            self.say("[yellow]Add at least one waypoint first.[/]")
            return
        probs = waypoint_problems(self.seq.waypoints, self.arm.ranges())
        if probs:
            self.say(f"[red]Not started. {escape(probs[0])}[/]")
            return
        n = len(self.seq)

        def go():
            self.last_loop = loop
            self.run_bus(self.arm.start_play, self.seq.waypoints, self.seq.speed_dps, loop)
        if not ask or self.arm.play_on:
            go()
            return
        self.ask("Play the sequence in a loop?" if loop else "Play the sequence?",
                 f"All four motors switch on and hold where they are.\nThe arm goes slowly to waypoint 1, then plays "
                 f"{n} waypoint{'s' if n > 1 else ''} at up to {self.seq.speed_dps:.0f}°/s"
                 f"{', round and round until you press Stop' if loop else ''}.\n"
                 "Keep the space around the arm clear. STOP (Space) switches every motor off: the arm drops.",
                 go, "Play in a loop" if loop else "Play")

    # ---- the Measure tab ----
    MEAS_STEPS = ("Get ready", "Shoulder", "Elbow", "Result")
    MEAS_JOINT = {1: "J2", 2: "J3"}

    def meas_text(self) -> str:
        step = self.meas_step
        if step == 0:
            return ("[b]Get ready.[/b] You need: the 6 V supply switched on, a clear space around the arm, and about "
                    "15 minutes. The arm must start standing [b]straight up[/b]. To stand it up: hold the arm, press "
                    "[b]Relax shoulder and elbow[/b], move it by hand, and let go once it balances. "
                    "Then press [b]Check the arm[/b], and [b]Next step[/b].")
        if step == 3:
            return ("[b]Result.[/b] What the measurements found, in plain words. [b]Save the result[/b] keeps it on "
                    f"this computer ({escape(self.result_path)}); the web console can read that file. Nothing in "
                    "the servos changes.")
        key = self.MEAS_JOINT[step]
        n = len(sysid.POSES[key])
        what = ("the shoulder leans the arm forward a little more each time, from upright to 45° forward"
                if key == "J2" else
                "the shoulder stays upright and the forearm leans out a little more each time, until it is level")
        last = self.meas_last.get(key)
        done = ""
        if last and not self.meas_running:
            if last["stopped"]:
                done = (f"\n[yellow]Stopped: {escape(last['stopped'])}[/] "
                        + ("Every motor is off." if last["stop"] else "The joints hold where they are: support the arm "
                           "before relaxing it.")
                        + (f" [b]Carry on[/b] continues from pose {last['carry_from']} (stand the arm up first if it "
                           "is lower than that pose)." if last["carry_from"] else "") + " [b]Start[/b] measures again "
                           "from the first pose.")
            else:
                done = f"\n[green]Done: {n} poses measured.[/] Press [b]Next step[/b]."
        return (f"[b]{self.MEAS_STEPS[step]}[/b] ({n} poses, about {n} minutes): {what}. At each pose the motor "
                "holds the arm, then lets go a little at a time until the arm just starts to sink, a degree or two. "
                "Then it moves on to the next pose, lower down. Start with the arm standing straight up; keep a hand "
                "close under the forearm. Press [b]Start[/b]." + done)

    def refresh_measure(self) -> None:
        marks = []
        for i, name in enumerate(self.MEAS_STEPS):
            key = self.MEAS_JOINT.get(i)
            ok = key and self.meas_last.get(key) and not self.meas_last[key]["stopped"]
            mark = "[b cyan]▶[/]" if i == self.meas_step else "[green]✓[/]" if ok else "·"
            marks.append(f"{mark} {i + 1} {name}")
        self.query_one("#meas-steps", Static).update("     ".join(marks))
        self.query_one("#meas-pose", Static).update(
            "[b]Arm now:[/b] " + "  ·  ".join(
                f"{s.joint.name} {s.angle:+.1f}°" + (" [green]on[/]" if s.torque else "")
                if s.online and s.fb else f"{s.joint.name} —" for s in self.arm.states))
        self.query_one("#meas-text", Static).update(self.meas_text())
        t = self.meas_tester[-1] if self.meas_tester else None
        status = (t.status if t and self.meas_running else
                  "[b green]Measuring…[/]" if self.meas_running else "Not measuring.")
        self.query_one("#meas-status", Static).update(("[b green]● [/]" if self.meas_running else "") + escape(status))
        self.query_one("#meas-status", Static).set_class(self.meas_step not in (1, 2) and not self.meas_running, "hidden")
        last = self.meas_last.get(self.MEAS_JOINT.get(self.meas_step, ""), {})
        carry = self.query_one("#meas-carry", Button)
        carry.set_class(not (last.get("carry_from") and not self.meas_running), "hidden")
        if last.get("carry_from"):
            carry.label = f"Carry on from pose {last['carry_from']}"
        for bid in ("#meas-check", "#meas-relax", "#meas-back", "#meas-next", "#meas-save"):
            self.query_one(bid, Button).disabled = self.meas_running
        self.query_one("#meas-start", Button).disabled = self.meas_running or self.meas_step not in (1, 2)
        self.query_one("#meas-save", Button).disabled = self.meas_running or self.meas_result is None

    def meas_problem(self, key: str, from_pose: int = 1) -> str | None:
        why = sysid.start_problem(self.arm, key, from_pose)
        if why:
            return why
        low = [s for s in self.arm.states if s.online and s.fb and s.joint.key in ("J1", "J2", "J3")
               and 0 < s.fb.volt < 5.5]
        if low:
            return f"The supply is low ({low[0].fb.volt:.1f} V at {low[0].label}): switch on the 6 V supply."
        return None

    def measure_start(self, carry_from: int = 1) -> None:
        key = self.MEAS_JOINT[self.meas_step]
        why = self.meas_problem(key, carry_from)
        if why:
            self.say(f"[yellow]Not started. {escape(why)}[/]")
            return
        n = len(sysid.POSES[key]) - carry_from + 1
        name = self.arm.state(key).joint.name.lower()

        def go():
            o = sysid.options(["poses", "--joint", key, "--out", self.measure_dir, "--yes",
                               "--from-pose", str(carry_from)] + self.measure_args)
            demo = isinstance(self.arm.bus.t, SimTransport)
            self.meas_tester.clear()
            self.meas_running = True

            def say(m: str) -> None:
                self.call_from_thread(self.say, escape(m))

            def job():
                try:
                    res = sysid.measure(self.arm, "poses", key, o, demo=demo, say=say, cancel=lambda: self.quitting,
                                        tester=self.meas_tester)
                except Exception as e:      # noqa: BLE001
                    res = {"path": None, "stopped": f"error: {e}", "stop": False, "carry_from": None}
                self.call_from_thread(self.measure_done, key, res)
            self.run_worker(job, thread=True, group="measure")
        self.ask(f"Measure the {name}?",
                 f"The shoulder and elbow switch on and hold. Then the {name} goes through {n} poses, about "
                 f"{n} minutes, sinking a degree or two at each one.\nKeep a hand close under the forearm, not "
                 "touching. STOP (Space) switches every motor off: the arm drops.", go, "Start")

    def measure_done(self, key: str, res: dict) -> None:
        self.meas_running = False
        self.meas_last[key] = res
        if res["path"]:
            self.meas_logs.append(res["path"])
        name = self.arm.state(key).joint.name
        if res["stopped"]:
            self.say(f"[yellow]{name} measurement stopped: {escape(res['stopped'])}[/]")
        else:
            self.say(f"[green]{name} measured.[/] Press [b]Next step[/b] on tab 7.")
        self.refresh_measure()

    def measure_result(self) -> None:
        import glob
        paths = self.meas_logs or sorted(glob.glob(os.path.join(self.measure_dir, "sysid_poses_*.json")))
        docs = []
        for p in paths:
            try:
                docs.append(sysid.load_log(p))
            except (OSError, ValueError) as e:
                self.say(f"[yellow]Skipped {escape(os.path.basename(p))}: {escape(str(e))}[/]")
        doc = sysid.make_result(docs, [os.path.basename(p) for p in paths])
        self.meas_result = doc if doc["joints"] else None
        self.query_one("#meas-result", Static).update(
            "\n".join("• " + escape(w) for w in sysid.result_words(doc)) if doc["joints"]
            else "[yellow]Nothing measured yet: go back and measure the shoulder and the elbow.[/]")

    def on_measure_button(self, bid: str) -> None:
        if self.meas_running:
            return
        if bid == "meas-check":
            key = self.MEAS_JOINT.get(self.meas_step, "J2")
            why = self.meas_problem(key)
            self.say(f"[yellow]{escape(why)}[/]" if why else
                     "[green]The arm is ready:[/] both joints answer, the supply is on and the arm stands upright.")
        elif bid == "meas-relax":
            def relax():
                for k in ("J3", "J2"):
                    st = self.arm.state(k)
                    if st.online:
                        self.run_bus(self.arm.hold, st, False)
            self.ask("Relax the shoulder and elbow?",
                     "Hold the arm with your hand first: the shoulder and elbow motors switch off and the arm "
                     "will drop.\nThen stand it straight up by hand and let go once it balances.", relax, "Relax")
        elif bid == "meas-start":
            self.measure_start()
        elif bid == "meas-carry":
            last = self.meas_last.get(self.MEAS_JOINT.get(self.meas_step, ""), {})
            if last.get("carry_from"):
                self.measure_start(last["carry_from"])
        elif bid in ("meas-next", "meas-back"):
            self.meas_step = max(0, min(3, self.meas_step + (1 if bid == "meas-next" else -1)))
            if self.meas_step == 3:
                self.measure_result()
            self.refresh_measure()
        elif bid == "meas-save" and self.meas_result:
            try:
                sysid.write_result(self.meas_result, self.result_path)
                self.query_one("#meas-saved", Static).update(f"Saved to {escape(self.result_path)}")
                self.say(f"[green]Result saved to {escape(self.result_path)}.[/]")
            except OSError as e:
                self.say(f"[red]Could not save the result: {escape(str(e))}[/]")

    def on_teach_button(self, bid: str) -> None:
        i = self.teach_row()
        needs_row = bid in ("teach-up", "teach-down", "teach-replace", "teach-goto", "teach-grip", "teach-wait-down",
                            "teach-open-now", "teach-open-down", "teach-open-up", "teach-squeeze", "teach-grab-down",
                            "teach-grab-up",
                            "teach-wait-up", "teach-remove")
        if needs_row and i is None:
            self.say("Add a waypoint first.")
            return
        if bid == "teach-add":
            self.teach_add()
        elif bid == "teach-replace":
            self.teach_add(replace=i)
        elif bid in ("teach-up", "teach-down"):
            self.render_teach(select=self.seq.move(i, -1 if bid == "teach-up" else 1))
        elif bid == "teach-remove":
            self.seq.remove(i)
            self.say(f"Waypoint {i + 1} removed.")
            self.render_teach()
        elif bid == "teach-grip":
            order = list(GRIP_WORDS)
            self.seq.set_gripper(i, order[(order.index(self.seq.waypoints[i]["gripper"]) + 1) % len(order)])
            self.render_teach()
        elif bid in ("teach-wait-down", "teach-wait-up"):
            self.seq.set_pause(i, self.seq.waypoints[i]["pause_s"] + (0.5 if bid == "teach-wait-up" else -0.5))
            self.render_teach()
        elif bid == "teach-goto":
            w = self.seq.waypoints[i]
            probs = waypoint_problems([w], self.arm.ranges())
            if probs:
                self.say(f"[red]{escape(probs[0].replace('Waypoint 1', f'Waypoint {i + 1}'))}[/]")
                return
            go = lambda: self.run_bus(self.arm.go_to_pose, w["deg"])  # noqa: E731
            if self.arm.play_on:
                go()
            else:
                self.ask(f"Move the arm to waypoint {i + 1}?", "All four motors switch on and the arm moves slowly "
                         "to this pose, the gripper too. Then it holds there.", go, "Move it")
        elif bid in ("teach-play", "teach-loop"):
            self.teach_play(bid == "teach-loop")
        elif bid == "teach-stop":
            self.run_bus(self.arm.stop_play)
        elif bid == "teach-restart":
            if self.last_loop is None:
                self.say("Press Play first.")
            else:
                self.teach_play(self.last_loop, ask=False)
        elif bid in ("teach-open-now", "teach-open-down", "teach-open-up"):
            if bid == "teach-open-now":
                g = self.arm.state("J4")
                if not g.online or g.fb is None:
                    self.say("The gripper is not connected.")
                    return
                self.seq.set_opening(i, g.angle)
            else:
                self.seq.set_opening(i, self.seq.waypoints[i]["deg"]["J4"] + (5 if bid == "teach-open-up" else -5))
            self.seq.set_gripper(i, "to")
            self.say(f"Waypoint {i + 1}: the gripper opens to {self.seq.waypoints[i]['deg']['J4']:+.1f}°.")
            self.render_teach()
        elif bid in ("teach-grab-down", "teach-grab-up"):
            w = self.seq.waypoints[i]
            self.seq.set_grab_ma(i, w["grab_ma"] + (25 if bid == "teach-grab-up" else -25))
            self.arm.set_squeeze(w["grab_ma"])          # a squeeze going on follows at once
            self.render_teach()
        elif bid == "teach-squeeze":
            w = self.seq.waypoints[i]
            if w["gripper"] != "grab":
                self.seq.set_gripper(i, "grab")
                self.render_teach()
            self.run_bus(self.arm.squeeze, w["grab_ma"])
        elif bid == "teach-release":
            self.run_bus(self.arm.release_grip)
        elif bid in ("teach-slower", "teach-faster"):
            step = 5 if bid == "teach-faster" else -5
            self.seq.speed_dps = max(TEACH_MIN_DPS, min(TEACH_MAX_DPS, self.seq.speed_dps + step))
            self.arm.set_play_speed(self.seq.speed_dps)
            self.render_teach()
        elif bid == "teach-save":
            path = os.path.expanduser(self.query_one("#teach-path", Input).value.strip())
            if not len(self.seq):
                self.say("There are no waypoints to save yet.")
                return
            try:
                write_profile_file(path, self.seq.to_file())
                self.say(f"[green]Saved {len(self.seq)} waypoints to {escape(path)}.[/]")
            except OSError as e:
                self.say(f"[red]Could not save {escape(path)}: {escape(str(e))}[/]")
        elif bid == "teach-load":
            path = os.path.expanduser(self.query_one("#teach-path", Input).value.strip())
            nxt, why = read_sequence_file(path)
            if nxt is None:
                self.say(f"[red]{escape(why)}[/]")
                return

            def use():
                self.seq = nxt
                self.render_teach(select=0)
                self.say(f"[green]Loaded {len(nxt)} waypoints from {escape(path)}.[/]")
                probs = waypoint_problems(nxt.waypoints, self.arm.ranges())
                if probs:
                    self.say(f"[yellow]{escape(probs[0])}[/]")
            if len(self.seq):
                self.ask("Load this sequence?", f"The {len(self.seq)} waypoints in the list are replaced by the "
                         f"{len(nxt)} in {escape(os.path.basename(path))}.", use, "Load it")
            else:
                use()
        elif bid == "teach-clear":
            if len(self.seq):
                def clear():
                    self.seq.clear()
                    self.render_teach()
                self.ask("Remove all waypoints?", f"The {len(self.seq)} waypoints in the list are removed. Save "
                         "them to a file first if you want to keep them.", clear, "Remove them")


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
        from arm import add_sim_gravity
        add_sim_gravity(transport.servos)       # the arm's weight in force mode, for the Measure tab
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
    note = ""
    if os.path.exists(PROFILE_PATH):
        p, why = read_profile_file(PROFILE_PATH)
        ok, msg = arm.apply_profile(p) if p else (False, why)
        note = (f"Using the arm profile kept on this computer ({PROFILE_PATH})." if ok
                else f"The arm profile kept on this computer was not used: {why}")
    try:
        if a.check:
            check(arm)
        else:
            RoboArmConsole(arm, note).run()
    finally:
        arm.bus.close()


if __name__ == "__main__":
    main()
