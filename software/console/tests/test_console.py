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
    return RoboArmConsole(Arm(Bus(SimTransport())))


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
    app = RoboArmConsole(Arm(Bus(SimTransport([SimServo(1)]))))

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
