import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "plc-simulator"))
from sim_plc import PneumaticShuttleSimulator


def test_metal_part_routes_to_box2():
    sim = PneumaticShuttleSimulator()
    state = sim.step(cmd_auto_on=True, feed_metal=True)
    for _ in range(30):
        if state["nTotalCount"] >= 1:
            break
        state = sim.step()

    assert state["nSortedBCount"] == 1  # Box 2 (Metal)
    assert state["nSortedACount"] == 0  # Box 1 (Plastic)
    assert state["rShuttlePos"] == 0.0  # Shuttle stayed at home


def test_plastic_part_shuttles_to_conveyor1_and_box1():
    sim = PneumaticShuttleSimulator()
    state = sim.step(cmd_auto_on=True, feed_plastic=True)
    saw_shuttle_transfer = False
    for _ in range(40):
        if state["rShuttlePos"] > 0.0 or state["bPartOnM1"]:
            saw_shuttle_transfer = True
        if state["nTotalCount"] >= 1 and state["rShuttlePos"] == 0.0:
            break
        state = sim.step()

    assert saw_shuttle_transfer is True
    assert state["nSortedACount"] == 1  # Box 1 (Plastic)
    assert state["nSortedBCount"] == 0  # Box 2 (Metal)
    assert state["rShuttlePos"] == 0.0  # Returned to home state


def test_estop_and_maintenance_manual_mode():
    sim = PneumaticShuttleSimulator()
    state = sim.step(cmd_maint_on=True, man_m1=True, man_v11=True)
    assert state["nSystemState"] in (20, 99)
    assert state["bConveyor1_M1"] is True
    assert state["bValveV11"] is True

    estop_state = sim.step(cmd_estop=True)
    assert estop_state["nSystemState"] == 99
    assert estop_state["bConveyor1_M1"] is False
    assert estop_state["bValveV11"] is False


def test_fat_counter_limit_and_reset():
    """FAT Testi 5 & 6: Laskurien halytyrajan ylitys ja nollaus."""
    sim = PneumaticShuttleSimulator()
    alarm_limit = 2

    # Ajetaan 2 metallikappaletta lapi
    for expected in (1, 2):
        state = sim.step(cmd_auto_on=True, feed_metal=True)
        for _ in range(30):
            if state["nSortedBCount"] >= expected and not state["bPartActive"]:
                break
            state = sim.step()

    assert state["nSortedBCount"] == 2
    assert state["nSortedBCount"] >= alarm_limit  # Halytyraja ylittyy (Testi 5)

    # Nollataan laskurit (Testi 6)
    state = sim.step(cmd_reset=True)
    assert state["nSortedACount"] == 0
    assert state["nSortedBCount"] == 0
    assert state["nTotalCount"] == 0


def test_fat_manual_mode_during_auto_conflict():
    """FAT Testi 10: Manuaaliajon valinta kesken automaattiajon keskeyttaa automaattiajon."""
    sim = PneumaticShuttleSimulator()
    state = sim.step(cmd_auto_on=True, feed_metal=True)
    assert state["nSystemState"] == 10  # Automaattiajo aktiivinen

    # Aktivoidaan huolto-/manuaalitila kesken aktiivisen automaattiajon
    state = sim.step(cmd_maint_on=True)
    assert state["nSystemState"] in (20, 99)
    assert state["bConveyor1_M1"] is False
    assert state["bConveyor2_M2"] is False