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
    assert state["nSystemState"] == 20
    assert state["bConveyor1_M1"] is True
    assert state["bValveV11"] is True

    estop_state = sim.step(cmd_estop=True)
    assert estop_state["nSystemState"] == 99
    assert estop_state["bConveyor1_M1"] is False
    assert estop_state["bValveV11"] is False
def test_fat_counter_limit_and_reset():
    """FAT Testi 5 & 6: Laskurien hälytysrajan ylitys ja nollaus."""
    plc = PneumaticShuttleSimulator()
    alarm_limit = 2

    # Ajetaan 2 metallikappaletta läpi
    for _ in range(2):
        plc.step(cmd_start=True, feed_metal=True)
        for _ in range(25):
            snap = plc.step()
            if snap["nStepSeq"] == 0 and not snap["bPartActive"]:
                break

    snap = plc.step()
    assert snap["nBox2Metal"] == 2
    assert snap["nBox2Metal"] >= alarm_limit  # Hälytysraja ylittyy (Testi 5)

    # Nollataan laskurit (Testi 6)
    snap = plc.step(cmd_reset=True)
    assert snap["nBox1Plastic"] == 0
    assert snap["nBox2Metal"] == 0
    assert snap["nTotalSorted"] == 0


def test_fat_manual_mode_during_auto_conflict():
    """FAT Testi 10: Manuaaliajon valinta kesken automaattiajon keskeyttää automaattiajon."""
    plc = PneumaticShuttleSimulator()
    snap = plc.step(cmd_start=True, feed_metal=True)
    assert snap["bAutoMode"] is True

    # Aktivoidaan huolto-/manuaalitila kesken aktiivisen automaattiajon
    snap = plc.step(cmd_maint_on=True)
    assert snap["bMaintenanceMode"] is True
    assert snap["bAutoMode"] is False
    assert snap["bConveyor1_M1"] is False
    assert snap["bConveyor2_M2"] is False