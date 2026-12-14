"""Drive the console with Textual's headless pilot against the simulated arm."""
import asyncio
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from textual.widgets import Button, DataTable, Input, RadioSet, Static, TabbedContent  # noqa: E402

from arm import Arm  # noqa: E402
from hd1910 import MODE_SPEED, Bus, SimServo, SimTransport  # noqa: E402
from roboarm_console import Confirm, QuitDialog, RoboArmConsole  # noqa: E402


async def wait_for(pilot, cond, secs=3.0):
    await pilot.pause(0.3)              # let the first layout finish before clicking
    for _ in range(int(secs / 0.05)):
        if cond():
            return True
        await pilot.pause(0.05)
    return cond()


@pytest.fixture
def app():
    return RoboArmConsole(Arm(Bus(SimTransport())), sequence_path=None)   # never the real ~/.config file


def test_move_tab_hold_and_go(app):
    async def run():
        async with app.run_test(size=(140, 50)) as pilot:
            st = app.arm.state("J1")
            assert await wait_for(pilot, lambda: st.online)
            await pilot.click("#hold")
            assert await wait_for(pilot, lambda: st.torque)
            app.query_one("#move-value", Input).value = "25"
            await pilot.click("#move-go")
            assert await wait_for(pilot, lambda: abs(st.angle - 25) < 0.5, 4)
            await pilot.click("#adj-p10")
            assert await wait_for(pilot, lambda: st.goal_deg == 35)
            assert "J1 Base" in str(app.query_one("#move-status", Static).render())
            await pilot.press("space")
            assert await wait_for(pilot, lambda: not any(s.torque for s in app.arm.states))
    asyncio.run(run())


def test_speed_mode_via_radio(app):
    async def run():
        async with app.run_test(size=(140, 50)) as pilot:
            st = app.arm.state("J1")
            assert await wait_for(pilot, lambda: st.online)
            modes = app.query_one("#move-mode", RadioSet)
            modes.query("RadioButton")[1].value = True
            assert await wait_for(pilot, lambda: st.mode == MODE_SPEED)
            await pilot.click("#hold")
            assert await wait_for(pilot, lambda: st.torque)
            await pilot.click("#adj-p10")
            assert await wait_for(pilot, lambda: st.speed_dps > 0)
            await pilot.click("#move-zero")
            assert await wait_for(pilot, lambda: st.speed_dps == 0)
    asyncio.run(run())


def test_center_tab_save_center(app):
    async def run():
        async with app.run_test(size=(160, 50)) as pilot:
            app.query_one(TabbedContent).active = "tab-center"
            st = app.arm.state("J1")
            assert await wait_for(pilot, lambda: st.online)
            await pilot.click("#cset-J1")
            assert isinstance(app.screen, Confirm)
            await pilot.click("#yes")
            assert await wait_for(pilot, lambda: st.fb and abs(st.angle) < 0.2)
    asyncio.run(run())


def test_ids_tab_scan_and_change():
    app = RoboArmConsole(Arm(Bus(SimTransport([SimServo(1)]))), sequence_path=None)

    async def run():
        async with app.run_test(size=(140, 50)) as pilot:
            app.query_one(TabbedContent).active = "tab-ids"
            await pilot.pause(0.2)
            app.query_one("#scan", Button).press()
            await pilot.pause(0.3)
            assert await wait_for(pilot, lambda: app.scan_ids == [1])
            app.query_one("#id-custom", Input).value = "3"
            app.query_one("#id-apply", Button).press()
            await pilot.pause(0.3)
            await pilot.click("#yes")
            assert await wait_for(pilot, lambda: app.scan_ids == [3])
            assert app.query_one("#scan-table", DataTable).row_count == 1
    asyncio.run(run())


def test_readings_and_settings(app):
    async def run():
        async with app.run_test(size=(160, 50)) as pilot:
            app.query_one(TabbedContent).active = "tab-readings"
            assert await wait_for(pilot, lambda: app.query_one("#readings", DataTable).row_count == 4)
            app.query_one(TabbedContent).active = "tab-settings"
            await pilot.pause(0.2)
            app.query_one("#set-read", Button).press()
            await pilot.pause(0.3)
            assert await wait_for(pilot, lambda: app.query_one("#set-kp", Input).value == "32")
            app.query_one("#set-kp", Input).value = "40"
            app.query_one("#set-save", Button).press()
            await pilot.pause(0.3)
            assert isinstance(app.screen, Confirm)
            await pilot.click("#yes")
            assert await wait_for(pilot, lambda: app.arm.read_settings(1)["kp"] == 40)
    asyncio.run(run())


def test_quit_relaxes(app):
    async def run():
        async with app.run_test(size=(140, 50)) as pilot:
            st = app.arm.state("J1")
            assert await wait_for(pilot, lambda: st.online)
            await pilot.click("#hold")
            assert await wait_for(pilot, lambda: st.torque)
            await pilot.press("q")
            assert isinstance(app.screen, QuitDialog)
            await pilot.click("#relax")
        assert not app.arm.bus.feedback(1) is None
        assert app.arm.bus.r1(1, 40) == 0
    asyncio.run(run())


def test_limit_buttons_on_the_move_tab(app):
    """Short cable: the shoulder's highest angle is set where it is now, from the Move tab."""
    async def run():
        async with app.run_test(size=(140, 60)) as pilot:
            st = app.arm.state("J2")
            assert await wait_for(pilot, lambda: st.online)
            app.query_one("#move-joint", RadioSet).query("RadioButton")[1].value = True
            assert await wait_for(pilot, lambda: app.sel == "J2")
            here = round(st.angle, 1)
            app.query_one("#lim-hi", Button).press()
            assert await wait_for(pilot, lambda: isinstance(app.screen, Confirm))
            await pilot.click("#yes")
            assert await wait_for(pilot, lambda: st.range == (-120, here))
            assert "narrowed in Settings" in str(app.query_one("#move-status", Static).render())
            app.query_one("#lim-clear", Button).press()
            assert await wait_for(pilot, lambda: isinstance(app.screen, Confirm))
            await pilot.click("#yes")
            assert await wait_for(pilot, lambda: st.range is None)
    asyncio.run(run())


def test_teach_tab_add_play_and_keep(tmp_path):
    """Teach two poses by hand (motors off), play them, and find the sequence kept on the next start."""
    keep = str(tmp_path / "sequence.json")
    t = SimTransport()
    app = RoboArmConsole(Arm(Bus(t)), sequence_path=keep)

    def by_hand(deg):          # every servo counts the other way to the model (Joint.sign)
        for s, d in zip(t.servos, deg):
            s.raw = (2048 - d * 4096 / 360) % 4096

    async def run():
        async with app.run_test(size=(160, 60)) as pilot:
            arm = app.arm
            assert await wait_for(pilot, lambda: all(s.online for s in arm.states))
            app.query_one(TabbedContent).active = "tab-teach"
            by_hand([0, -10, 20, 0])
            await pilot.pause(0.2)
            app.query_one("#teach-add", Button).press()
            assert await wait_for(pilot, lambda: len(app.seq) == 1)     # press() only queues the click
            by_hand([30, -30, 45, -20])
            await pilot.pause(0.2)
            app.query_one("#teach-add", Button).press()
            assert await wait_for(pilot, lambda: len(app.seq) == 2)
            assert app.query_one("#teach-table", DataTable).row_count == 2
            assert abs(app.seq.waypoints[1]["deg"]["J1"] - 30) < 0.2
            app.query_one("#teach-wait-up", Button).press()          # waypoint 2 is selected
            assert await wait_for(pilot, lambda: app.seq.waypoints[1]["pause_s"] == 0.5)
            for _ in range(6):
                app.query_one("#teach-faster", Button).press()
            assert await wait_for(pilot, lambda: app.seq.speed_dps == 60)
            app.query_one("#teach-open-up", Button).press()          # waypoint 2: the gripper opens to -15
            assert await wait_for(pilot, lambda: app.seq.waypoints[1]["gripper"] == "to")
            assert abs(app.seq.waypoints[1]["deg"]["J4"] + 15) < 0.2
            app.query_one("#teach-grab-up", Button).press()
            assert await wait_for(pilot, lambda: app.seq.waypoints[1]["grab_ma"] == 525)
            t.servos[3].wall = (0, 4095)                              # nothing in the gripper: it closes all the way
            app.query_one("#teach-squeeze", Button).press()          # waypoint 2: grab, try the squeeze
            assert await wait_for(pilot, lambda: arm.squeeze_on)
            assert app.seq.waypoints[1]["gripper"] == "grab"
            assert await wait_for(pilot, lambda: "nothing between" in str(app.query_one("#teach-grab", Static).render()), 5)
            app.query_one("#teach-release", Button).press()
            assert await wait_for(pilot, lambda: not arm.squeeze_on)
            app.seq.set_gripper(1, "to")                             # back to the opening, for the replay below
            app.render_teach()
            app.query_one("#teach-play", Button).press()
            assert await wait_for(pilot, lambda: isinstance(app.screen, Confirm))
            await pilot.click("#yes")
            assert await wait_for(pilot, lambda: arm.play_on)
            assert await wait_for(pilot, lambda: "waypoint" in str(app.query_one("#teach-status", Static).render()))
            assert await wait_for(pilot, lambda: not arm.play_on, 15)
            assert all(s.torque for s in arm.states)
            assert abs(arm.state("J1").angle - 30) < 1.5 and abs(arm.state("J3").angle - 45) < 1.5
            assert abs(arm.state("J4").angle + 15) < 2.5
            await pilot.press("space")
            assert await wait_for(pilot, lambda: not any(s.torque for s in arm.states))
    asyncio.run(run())
    again = RoboArmConsole(Arm(Bus(SimTransport())), sequence_path=keep)
    assert len(again.seq) == 2 and again.seq.speed_dps == 60 and again.seq.waypoints[1]["grab_ma"] == 525


def measure_app(tmp_path):
    from arm import add_sim_gravity
    t = SimTransport()
    add_sim_gravity(t.servos, scale=1.3)
    app = RoboArmConsole(Arm(Bus(t)), sequence_path=None, measure_dir=str(tmp_path),
                         result_path=str(tmp_path / "sysid.json"),
                         measure_args=["--try-s", "0.2", "--step-ma", "39", "--settle-s", "0.05", "--max-poses", "3"])
    return app, t


async def start_measuring(app, pilot):
    await pilot.click("#meas-start")
    assert await wait_for(pilot, lambda: isinstance(app.screen, Confirm))
    await pilot.click("#yes")
    assert await wait_for(pilot, lambda: app.meas_running)


def test_measure_tab_shoulder_elbow_result(tmp_path):
    import json
    import sysid
    app, t = measure_app(tmp_path)

    async def run():
        async with app.run_test(size=(160, 60)) as pilot:
            assert await wait_for(pilot, lambda: app.arm.state("J2").online and app.arm.state("J3").online)
            app.query_one(TabbedContent).active = "tab-measure"
            await pilot.pause(0.5)
            await pilot.click("#meas-next")
            assert app.meas_step == 1
            await start_measuring(app, pilot)
            said = []
            app.say = lambda text, say=app.say: (said.append(text), say(text))
            app.run_bus(app.arm.hold, app.arm.state("J1"), False)   # another tab's command waits for the measurement
            assert any("measurement is running" in m for m in said)
            assert await wait_for(pilot, lambda: not app.meas_running, 90)
            assert app.meas_last["J2"]["stopped"] is None and app.meas_last["J2"]["path"]
            await pilot.click("#meas-next")
            assert app.meas_step == 2
            await pilot.click("#meas-start")                # the shoulder leans forward: it would have to lift
            await pilot.pause(0.3)
            assert not app.meas_running and not isinstance(app.screen, Confirm) and "J3" not in app.meas_last
            await pilot.click("#meas-relax")
            assert await wait_for(pilot, lambda: isinstance(app.screen, Confirm))
            await pilot.click("#yes")
            assert await wait_for(pilot, lambda: not app.arm.state("J2").torque and not app.arm.state("J3").torque)
            for sv in t.servos[1:3]:                        # the user stands the arm up by hand
                sv.raw = 2048.0
            await start_measuring(app, pilot)
            assert await wait_for(pilot, lambda: not app.meas_running, 90)
            assert app.meas_last["J3"]["stopped"] is None
            await pilot.click("#meas-next")
            assert app.meas_step == 3 and set(app.meas_result["joints"]) == {"J2", "J3"}
            await pilot.click("#meas-save")
            doc = json.loads((tmp_path / "sysid.json").read_text())
            assert sysid.check_result(doc)[0] is not None
            assert len(doc["logs"]) == 2
    asyncio.run(run())


def test_measure_tab_stop_switches_everything_off(tmp_path):
    app, _ = measure_app(tmp_path)

    async def run():
        async with app.run_test(size=(160, 60)) as pilot:
            assert await wait_for(pilot, lambda: app.arm.state("J2").online and app.arm.state("J3").online)
            app.query_one(TabbedContent).active = "tab-measure"
            await pilot.pause(0.5)
            await pilot.click("#meas-next")
            await start_measuring(app, pilot)
            await pilot.pause(1.5)
            await pilot.press("space")
            assert await wait_for(pilot, lambda: not app.meas_running, 10)
            assert app.meas_last["J2"]["stop"] and app.meas_last["J2"]["carry_from"]
            await pilot.pause(1.0)                           # nothing switches back on afterwards
            assert not any(s.torque for s in app.arm.states)
    asyncio.run(run())
