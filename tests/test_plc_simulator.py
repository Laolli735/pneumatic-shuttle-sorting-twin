import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "plc-simulator"))
from sim_plc import PneumaticShuttleSimulator


def test_metal_part_routes_to_box2():
    sim = PneumaticShuttleSimulator(); sim.auto_feed = False
    state = sim.step(cmd_auto_on=True, feed_metal=True)
    for _ in range(30):
        if state["nTotalCount"] >= 1:
            break
        state = sim.step()

    assert state["nSortedBCount"] == 1  # Box 2 (Metal)
    assert state["nSortedACount"] == 0  # Box 1 (Plastic)
    assert state["rShuttlePos"] == 0.0  # Shuttle stayed at home


def test_plastic_part_shuttles_to_conveyor1_and_box1():
    sim = PneumaticShuttleSimulator(); sim.auto_feed = False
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
    sim = PneumaticShuttleSimulator(); sim.auto_feed = False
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
    sim = PneumaticShuttleSimulator(); sim.auto_feed = False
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
    sim = PneumaticShuttleSimulator(); sim.auto_feed = False
    state = sim.step(cmd_auto_on=True, feed_metal=True)
    assert state["nSystemState"] == 10  # Automaattiajo aktiivinen

    # Aktivoidaan huolto-/manuaalitila kesken aktiivisen automaattiajon
    state = sim.step(cmd_maint_on=True)
    assert state["nSystemState"] in (20, 99)
    assert state["bConveyor1_M1"] is False
    assert state["bConveyor2_M2"] is False

def test_multi_part_feed_with_collision_prevention():
    """Verify multiple parts can run simultaneously while blocking overlapping feeds at A9."""
    sim = PneumaticShuttleSimulator(); sim.auto_feed = False

    # First feed places a metal part at Sensor A9 (x=0.08)
    sim.step(cmd_auto_on=True, feed_metal=True)
    assert sim.last_feed_accepted is True
    assert len(sim.parts) == 1

    # Immediate second feed is blocked because Sensor A9 infeed zone is still occupied
    sim.step(feed_plastic=True)
    assert sim.last_feed_accepted is False
    assert len(sim.parts) == 1

    # Advance a couple of steps until A9 clears, then place a second (plastic) part on the belt
    sim.step()
    sim.step()
    state = sim.step(feed_plastic=True)
    assert sim.last_feed_accepted is True
    assert len(sim.parts) == 2

    # Run until both parts complete sorting into Box 2 (metal) and Box 1 (plastic)
    for _ in range(45):
        if state["nTotalCount"] >= 2 and not state["bPartActive"]:
            break
        state = sim.step()

    assert state["nSortedBCount"] == 1
    assert state["nSortedACount"] == 1
    assert state["nTotalCount"] == 2

def test_shuttle_fault_and_maintenance_repair():
    """Verify shuttle fault halts line and requires explicit shuttle repair before resuming."""
    sim = PneumaticShuttleSimulator(); sim.auto_feed = False
    sim.step(cmd_auto_on=True)
    state = sim.step(cmd_shuttle_fault=True)
    assert state["nSystemState"] == 99
    assert state["bShuttleFault"] is True

    # Plain reset cannot clear a mechanical shuttle fault
    state = sim.step(cmd_reset=True)
    assert state["nSystemState"] == 99
    assert state["bShuttleFault"] is True

    # Maintenance repair clears shuttle fault and resets shuttle position
    state = sim.step(cmd_repair_shuttle=True)
    assert state["bShuttleFault"] is False
    assert state["rShuttlePos"] == 0.0
    state = sim.step(cmd_reset=True)
    assert state["nSystemState"] == 0


def test_oversized_part_jams_at_shuttle_and_can_be_cleared():
    """Verify oversized part stops the line at the shuttle entrance until removed."""
    sim = PneumaticShuttleSimulator(); sim.auto_feed = False
    state = sim.step(cmd_auto_on=True, feed_oversized=True)
    for _ in range(10):
        state = sim.step()
        if state["bOversizeJam"]:
            break

    assert state["bOversizeJam"] is True
    assert state["nSystemState"] == 99
    assert state["bConveyor2_M2"] is False

    # Clearing the oversized jam removes the blocking part and restores normal standby
    state = sim.step(cmd_clear_jam=True)
    assert state["bOversizeJam"] is False
    assert state["bPartActive"] is False
    state = sim.step(cmd_reset=True)
    assert state["nSystemState"] == 0

def test_continuous_auto_feed_spawns_parts_automatically():
    """Verify AUTO_RUN spawns alternating metal and plastic parts automatically when auto_feed is enabled."""
    sim = PneumaticShuttleSimulator()
    state = sim.step(cmd_auto_on=True)
    assert state["bAutoFeed"] is True
    assert state["bPartActive"] is True

    for _ in range(18):
        state = sim.step()

    assert state["nTotalCount"] >= 1
