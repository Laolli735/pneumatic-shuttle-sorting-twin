"""
Virtual PLC & Physics Simulator for the Dual-Conveyor Pneumatic Shuttle Sorting Line.

Siemens S7-1215C I/O Mapping (Proffa Conveyor):
- Inputs:  A4=I0.3 (Shuttle at M1), A5=I0.4 (Plastic stop), A7=I0.6 (Metal->Box2),
           A9=I1.0 (Infeed M2), E-Stop=I1.1
- Outputs: M1_CW=Q0.0, M1_CCW=Q0.1, M2_CCW=Q0.2, M2_CW=Q0.3,
           Shuttle_V11 (M2->M1)=Q0.4, Shuttle_V12 (M1->M2)=Q0.5

State Machine (`nSystemState`):
- 0  = IDLE (Waiting for auto start or manual maintenance mode)
- 10 = AUTO_RUN (Sorting plastic to Box 1 via shuttle, metal to Box 2)
- 20 = MANUAL_MAINT (Maintenance jogging mode for M1, M2, V11, V12)
- 99 = ESTOP_FAULT (Emergency stop or illegal auto-to-manual mode conflict)
"""
import asyncio
import datetime
import ipaddress
import os
import random
import secrets
import socket
from pathlib import Path

from asyncua import Server, ua
from asyncua.server.user_managers import CertificateUserManager
from cryptography import x509
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import rsa
from cryptography.x509.oid import ExtendedKeyUsageOID, NameOID
from dotenv import load_dotenv

ROOT_DIR = Path(__file__).resolve().parents[1]
load_dotenv(ROOT_DIR / ".env")

SERVER_CERT = Path(__file__).parent / "server_cert.der"
SERVER_KEY = Path(__file__).parent / "server_key.pem"
CLIENT_CERT = ROOT_DIR / "client_cert.der"

OPCUA_ENDPOINT = os.getenv("SIM_OPCUA_URL", "opc.tcp://0.0.0.0:4841")
PREFIX = "|var|CODESYS Control Win V3 x64.Application.PLC_PRG"


def ensure_server_certificates() -> None:
    if SERVER_CERT.exists() and SERVER_KEY.exists():
        return

    key = rsa.generate_private_key(public_exponent=65537, key_size=2048)
    subject = issuer = x509.Name([
        x509.NameAttribute(NameOID.COMMON_NAME, "PythonVirtualPLC"),
        x509.NameAttribute(NameOID.ORGANIZATION_NAME, "PneumaticShuttleSortingLine"),
    ])
    serial = secrets.randbits(127) | 1

    cert = (
        x509.CertificateBuilder()
        .subject_name(subject)
        .issuer_name(issuer)
        .public_key(key.public_key())
        .serial_number(serial)
        .not_valid_before(datetime.datetime.now(datetime.UTC) - datetime.timedelta(days=1))
        .not_valid_after(datetime.datetime.now(datetime.UTC) + datetime.timedelta(days=3650))
        .add_extension(x509.BasicConstraints(ca=False, path_length=None), critical=True)
        .add_extension(
            x509.KeyUsage(
                digital_signature=True,
                content_commitment=True,
                key_encipherment=True,
                data_encipherment=True,
                key_agreement=False,
                key_cert_sign=True,
                crl_sign=False,
                encipher_only=False,
                decipher_only=False,
            ),
            critical=True,
        )
        .add_extension(
            x509.ExtendedKeyUsage([ExtendedKeyUsageOID.SERVER_AUTH, ExtendedKeyUsageOID.CLIENT_AUTH]),
            critical=False,
        )
        .add_extension(
            x509.SubjectAlternativeName([
                x509.UniformResourceIdentifier("urn:python:virtualplc"),
                x509.DNSName("localhost"),
                x509.DNSName(socket.gethostname()),
                x509.IPAddress(ipaddress.IPv4Address("127.0.0.1")),
            ]),
            critical=False,
        )
        .sign(key, hashes.SHA256())
    )

    SERVER_KEY.write_bytes(
        key.private_bytes(
            serialization.Encoding.PEM,
            serialization.PrivateFormat.TraditionalOpenSSL,
            serialization.NoEncryption(),
        )
    )
    SERVER_CERT.write_bytes(cert.public_bytes(serialization.Encoding.DER))


class PneumaticShuttleSimulator:
    """Physics and sequence simulator for Dual-Conveyor Pneumatic Shuttle Sorting Line."""

    def __init__(self) -> None:
        self.system_state: int = 0   # 0=IDLE, 10=AUTO_RUN, 20=MANUAL_MAINT, 99=ESTOP_FAULT
        self.auto_mode: bool = False
        self.maint_mode: bool = False
        self.estop_active: bool = False

        # Actuators
        self.m1_running: bool = False
        self.m2_running: bool = False
        self.v11_extend: bool = False
        self.v12_retract: bool = False

        # Manual maintenance commands
        self.man_m1: bool = False
        self.man_m2: bool = False
        self.man_v11: bool = False
        self.man_v12: bool = False

        # Sensors (A9=infeed M2, A7=metal->Box2, A5=plastic stop at shuttle, A4=shuttle at M1)
        self.sensor_a9: bool = False
        self.sensor_a7: bool = False
        self.sensor_a5: bool = False
        self.sensor_a4: bool = False

        # Continuous positions (0.0 .. 1.0) for realistic 3D Digital Twin sync
        self.shuttle_pos: float = 0.0   # 0.0 = at Conveyor 2 (home), 1.0 = at Conveyor 1 (A4)
        self.part_active: bool = False
        self.part_is_metal: bool = False
        self.part_on_m1: bool = False
        self.part_x: float = 0.0        # 0.0 (A9) -> 0.55 (A7) -> 0.85 (A5/Shuttle) -> 1.0 (Box 1 / Box 2)
        self.step_seq: int = 0
        self._idle_wait: int = 0

        # Counters (Box 1 = Plastic / sorted_a, Box 2 = Metal / sorted_b)
        self.total_count: int = 0
        self.box1_plastic: int = 0
        self.box2_metal: int = 0

    def step(
        self,
        cmd_auto_on: bool = False,
        cmd_auto_off: bool = False,
        cmd_estop: bool = False,
        cmd_reset: bool = False,
        cmd_maint_on: bool = False,
        cmd_maint_off: bool = False,
        man_m1: bool | None = None,
        man_m2: bool | None = None,
        man_v11: bool | None = None,
        man_v12: bool | None = None,
        feed_metal: bool = False,
        feed_plastic: bool = False,
    ) -> dict[str, int | float | bool | str]:
        if cmd_estop:
            self.estop_active = True
            self.auto_mode = False
            self.maint_mode = False
            self.man_m1 = self.man_m2 = self.man_v11 = self.man_v12 = False

        if self.estop_active:
            self.system_state = 99
            self.m1_running = False
            self.m2_running = False
            self.v11_extend = False
            self.v12_retract = False
            if cmd_reset:
                self.estop_active = False
                self.system_state = 0
                self.step_seq = 0
            return self._snapshot()

        if cmd_reset:
            self.total_count = 0
            self.box1_plastic = 0
            self.box2_metal = 0

        if cmd_maint_on and self.auto_mode:
            # FAT Testi 10: Manuaaliajon valinta kesken automaattiajon keskeyttaa automaattiajon ja laukaisee vian
            self.auto_mode = False
            self.maint_mode = True
            self.estop_active = True
            self.system_state = 99
            self.m1_running = False
            self.m2_running = False
            self.v11_extend = False
            self.v12_retract = False
            return self._snapshot()

        if cmd_maint_on and not self.auto_mode:
            self.maint_mode = True
            self.step_seq = 0
        if cmd_maint_off:
            self.maint_mode = False
            self.man_m1 = self.man_m2 = self.man_v11 = self.man_v12 = False

        if cmd_auto_off:
            self.auto_mode = False
            self.step_seq = 0
        elif cmd_auto_on:
            self.auto_mode = True
            self.maint_mode = False
            self.man_m1 = self.man_m2 = self.man_v11 = self.man_v12 = False

        # Mode 20: Manual Maintenance Mode (Kohta 10)
        if self.maint_mode and not self.auto_mode:
            self.system_state = 20
            if man_m1 is not None:
                self.man_m1 = man_m1
            if man_m2 is not None:
                self.man_m2 = man_m2
            if man_v11 is not None:
                self.man_v11 = man_v11
                if man_v11:
                    self.man_v12 = False
            if man_v12 is not None:
                self.man_v12 = man_v12
                if man_v12:
                    self.man_v11 = False

            self.m1_running = self.man_m1
            self.m2_running = self.man_m2
            self.v11_extend = self.man_v11
            self.v12_retract = self.man_v12

            if self.v11_extend:
                self.shuttle_pos = min(1.0, self.shuttle_pos + 0.35)
            elif self.v12_retract:
                self.shuttle_pos = max(0.0, self.shuttle_pos - 0.35)

            if self.part_active:
                if self.part_on_m1 and self.m1_running:
                    self.part_x = min(1.0, self.part_x + 0.15)
                elif not self.part_on_m1 and self.m2_running:
                    self.part_x = min(1.0, self.part_x + 0.15)
                if 0.80 <= self.part_x <= 0.90:
                    self.part_on_m1 = self.shuttle_pos >= 0.8
                if self.part_x >= 1.0:
                    if self.part_on_m1:
                        self.box1_plastic += 1
                    else:
                        self.box2_metal += 1
                    self.total_count += 1
                    self.part_active = False

            self._update_sensors()
            return self._snapshot()

        # Mode 0: Idle / Stopped (Kohta 9)
        if not self.auto_mode:
            self.system_state = 0
            self.m1_running = False
            self.m2_running = False
            self.v11_extend = False
            self.v12_retract = self.shuttle_pos > 0.0
            if self.shuttle_pos > 0.0:
                self.shuttle_pos = max(0.0, self.shuttle_pos - 0.35)
            self._update_sensors()
            return self._snapshot()

        # Mode 10: Automatic Sequence (Kohdat 1–8)
        self.system_state = 10

        # Step 0: Home state, wait for part at Sensor A9
        if self.step_seq == 0:
            self.m1_running = False
            self.m2_running = False
            self.v11_extend = False
            if self.shuttle_pos > 0.0:
                self.v12_retract = True
                self.shuttle_pos = max(0.0, self.shuttle_pos - 0.35)
            else:
                self.v12_retract = False
                if not self.part_active:
                    if feed_metal or feed_plastic:
                        self._spawn_part(is_metal=feed_metal)
                    else:
                        self._idle_wait += 1
                        if self._idle_wait >= 2:
                            self._idle_wait = 0
                            self._spawn_part(is_metal=(random.random() < 0.5))
                if self.part_active:
                    self.step_seq = 10

        # Step 10: Conveyor 2 (M2) runs forward (right) from A9
        elif self.step_seq == 10:
            self.m2_running = True
            self.part_x += 0.14
            if self.part_is_metal and self.part_x >= 0.55:
                # Kohta 4: Metal reaches A7 -> continues to Box 2, then M2 stops
                self.step_seq = 20
            elif (not self.part_is_metal) and self.part_x >= 0.85:
                # Kohta 5: Plastic reaches A5 -> M2 stops at shuttle
                self.part_x = 0.85
                self.m2_running = False
                self.step_seq = 30

        # Step 20: Metal piece moves past A7 into Box 2, then M2 stops
        elif self.step_seq == 20:
            self.m2_running = True
            self.part_x += 0.15
            if self.part_x >= 1.0:
                self.m2_running = False
                self.box2_metal += 1
                self.total_count += 1
                self.part_active = False
                self.step_seq = 0  # Kohta 8: Return to home state

        # Step 30: Kohta 6: Pneumatic shuttle (V11) transfers plastic part to Conveyor 1
        elif self.step_seq == 30:
            self.m2_running = False
            self.v11_extend = True
            self.v12_retract = False
            self.shuttle_pos = min(1.0, self.shuttle_pos + 0.35)
            if self.shuttle_pos >= 1.0:
                # Kohta 7: Sensor A4 detects shuttle on Conveyor 1
                self.part_on_m1 = True
                self.v11_extend = False
                self.step_seq = 40

        # Step 40: Kohta 7: Conveyor 1 (M1) runs right into Box 1, then stops & shuttle retracts
        elif self.step_seq == 40:
            self.m1_running = True
            self.part_x += 0.05
            if self.part_x >= 1.03:
                self.m1_running = False
                self.box1_plastic += 1
                self.total_count += 1
                self.part_active = False
                self.part_on_m1 = False
                self.step_seq = 50

        # Step 50: Kohta 8: Retract pneumatic shuttle (V12) back to home state
        elif self.step_seq == 50:
            self.m1_running = False
            self.v11_extend = False
            self.v12_retract = True
            self.shuttle_pos = max(0.0, self.shuttle_pos - 0.35)
            if self.shuttle_pos <= 0.0:
                self.v12_retract = False
                self.step_seq = 0

        self._update_sensors()
        return self._snapshot()

    def _spawn_part(self, is_metal: bool) -> None:
        self.part_active = True
        self.part_is_metal = is_metal
        self.part_on_m1 = False
        self.part_x = 0.08

    def _update_sensors(self) -> None:
        self.sensor_a9 = self.part_active and (not self.part_on_m1) and (0.04 <= self.part_x <= 0.16)
        self.sensor_a7 = self.part_active and (not self.part_on_m1) and (0.50 <= self.part_x <= 0.62)
        self.sensor_a5 = self.part_active and (not self.part_on_m1) and (0.80 <= self.part_x <= 0.90)
        self.sensor_a4 = self.shuttle_pos >= 0.95

    def _snapshot(self) -> dict[str, int | float | bool | str]:
        return {
            "nSystemState": self.system_state,
            "nStep": self.step_seq,
            "bAutoMode": self.auto_mode,
            "bMaintMode": self.maint_mode,
            "bEStop": self.estop_active,
            "bConveyor1_M1": self.m1_running,
            "bConveyor2_M2": self.m2_running,
            "bValveV11": self.v11_extend,
            "bValveV12": self.v12_retract,
            "bSensorA9": self.sensor_a9,
            "bSensorA7": self.sensor_a7,
            "bSensorA5": self.sensor_a5,
            "bSensorA4": self.sensor_a4,
            "rShuttlePos": round(self.shuttle_pos, 2),
            "bPartActive": self.part_active,
            "bPartIsMetal": self.part_is_metal,
            "bPartOnM1": self.part_on_m1,
            "rPartX": round(self.part_x, 2),
            "nTotalCount": self.total_count,
            "nSortedACount": self.box1_plastic,  # Box 1 (Plastic)
            "nSortedBCount": self.box2_metal,    # Box 2 (Metal)
        }


async def run_simulator() -> None:
    ensure_server_certificates()

    cert_user_manager = CertificateUserManager()
    if CLIENT_CERT.exists():
        await cert_user_manager.add_user(str(CLIENT_CERT), "edge_gateway")

    server = Server(user_manager=cert_user_manager)
    await server.init()
    server.set_endpoint(OPCUA_ENDPOINT)
    server.set_server_name("Pneumatic Shuttle Sorting Line PLC Simulator")
    await server.set_application_uri("urn:python:virtualplc")

    server.set_security_policy([ua.SecurityPolicyType.Basic256Sha256_SignAndEncrypt])
    await server.load_certificate(str(SERVER_CERT))
    await server.load_private_key(str(SERVER_KEY))

    await server.register_namespace("http://opcfoundation.org/UA/PLC/")
    await server.register_namespace("urn:CODESYS:Server")
    ns_idx = await server.register_namespace("urn:CODESYS:Application")

    objects = server.nodes.objects
    plc_folder = await objects.add_folder(f"ns={ns_idx};s={PREFIX}", "PLC_PRG")

    def make_var(name: str, val, vtype):
        return plc_folder.add_variable(f"ns={ns_idx};s={PREFIX}.{name}", name, ua.Variant(val, vtype))

    tags = {
        "nSystemState": await make_var("nSystemState", 0, ua.VariantType.Int16),
        "nStep": await make_var("nStep", 0, ua.VariantType.Int16),
        "bAutoMode": await make_var("bAutoMode", False, ua.VariantType.Boolean),
        "bMaintMode": await make_var("bMaintMode", False, ua.VariantType.Boolean),
        "bEStop": await make_var("bEStop", False, ua.VariantType.Boolean),
        "bConveyor1_M1": await make_var("bConveyor1_M1", False, ua.VariantType.Boolean),
        "bConveyor2_M2": await make_var("bConveyor2_M2", False, ua.VariantType.Boolean),
        "bValveV11": await make_var("bValveV11", False, ua.VariantType.Boolean),
        "bValveV12": await make_var("bValveV12", False, ua.VariantType.Boolean),
        "bSensorA9": await make_var("bSensorA9", False, ua.VariantType.Boolean),
        "bSensorA7": await make_var("bSensorA7", False, ua.VariantType.Boolean),
        "bSensorA5": await make_var("bSensorA5", False, ua.VariantType.Boolean),
        "bSensorA4": await make_var("bSensorA4", False, ua.VariantType.Boolean),
        "rShuttlePos": await make_var("rShuttlePos", 0.0, ua.VariantType.Float),
        "bPartActive": await make_var("bPartActive", False, ua.VariantType.Boolean),
        "bPartIsMetal": await make_var("bPartIsMetal", False, ua.VariantType.Boolean),
        "bPartOnM1": await make_var("bPartOnM1", False, ua.VariantType.Boolean),
        "rPartX": await make_var("rPartX", 0.0, ua.VariantType.Float),
        "nTotalCount": await make_var("nTotalCount", 0, ua.VariantType.Int32),
        "nSortedACount": await make_var("nSortedACount", 0, ua.VariantType.Int32),
        "nSortedBCount": await make_var("nSortedBCount", 0, ua.VariantType.Int32),
        # Momentary HMI command pulses
        "bCmdStart": await make_var("bCmdStart", False, ua.VariantType.Boolean),
        "bCmdStop": await make_var("bCmdStop", False, ua.VariantType.Boolean),
        "bCmdReset": await make_var("bCmdReset", False, ua.VariantType.Boolean),
        "bSimFault": await make_var("bSimFault", False, ua.VariantType.Boolean),
        "bCmdMaintOn": await make_var("bCmdMaintOn", False, ua.VariantType.Boolean),
        "bCmdMaintOff": await make_var("bCmdMaintOff", False, ua.VariantType.Boolean),
        "bCmdManM1": await make_var("bCmdManM1", False, ua.VariantType.Boolean),
        "bCmdManM2": await make_var("bCmdManM2", False, ua.VariantType.Boolean),
        "bCmdManV11": await make_var("bCmdManV11", False, ua.VariantType.Boolean),
        "bCmdManV12": await make_var("bCmdManV12", False, ua.VariantType.Boolean),
        "bCmdFeedMetal": await make_var("bCmdFeedMetal", False, ua.VariantType.Boolean),
        "bCmdFeedPlastic": await make_var("bCmdFeedPlastic", False, ua.VariantType.Boolean),
    }

    writable_cmds = (
        "bCmdStart", "bCmdStop", "bCmdReset", "bSimFault",
        "bCmdMaintOn", "bCmdMaintOff",
        "bCmdManM1", "bCmdManM2", "bCmdManV11", "bCmdManV12",
        "bCmdFeedMetal", "bCmdFeedPlastic",
    )
    for key in writable_cmds:
        await tags[key].set_writable()

    sim = PneumaticShuttleSimulator()
    print(f"Pneumatic Shuttle PLC Simulator listening on {OPCUA_ENDPOINT} (ns={ns_idx})")

    async with server:
        while True:
            pulses = {}
            for key in writable_cmds:
                val = bool(await tags[key].read_value())
                pulses[key] = val
                if val:
                    await tags[key].write_value(False)

            state = sim.step(
                cmd_auto_on=pulses["bCmdStart"],
                cmd_auto_off=pulses["bCmdStop"],
                cmd_estop=pulses["bSimFault"],
                cmd_reset=pulses["bCmdReset"],
                cmd_maint_on=pulses["bCmdMaintOn"],
                cmd_maint_off=pulses["bCmdMaintOff"],
                man_m1=(not sim.man_m1) if pulses["bCmdManM1"] else None,
                man_m2=(not sim.man_m2) if pulses["bCmdManM2"] else None,
                man_v11=(not sim.man_v11) if pulses["bCmdManV11"] else None,
                man_v12=(not sim.man_v12) if pulses["bCmdManV12"] else None,
                feed_metal=pulses["bCmdFeedMetal"],
                feed_plastic=pulses["bCmdFeedPlastic"],
            )

            await tags["nSystemState"].write_value(ua.Variant(state["nSystemState"], ua.VariantType.Int16))
            await tags["nStep"].write_value(ua.Variant(state["nStep"], ua.VariantType.Int16))
            await tags["bAutoMode"].write_value(ua.Variant(state["bAutoMode"], ua.VariantType.Boolean))
            await tags["bMaintMode"].write_value(ua.Variant(state["bMaintMode"], ua.VariantType.Boolean))
            await tags["bEStop"].write_value(ua.Variant(state["bEStop"], ua.VariantType.Boolean))
            await tags["bConveyor1_M1"].write_value(ua.Variant(state["bConveyor1_M1"], ua.VariantType.Boolean))
            await tags["bConveyor2_M2"].write_value(ua.Variant(state["bConveyor2_M2"], ua.VariantType.Boolean))
            await tags["bValveV11"].write_value(ua.Variant(state["bValveV11"], ua.VariantType.Boolean))
            await tags["bValveV12"].write_value(ua.Variant(state["bValveV12"], ua.VariantType.Boolean))
            await tags["bSensorA9"].write_value(ua.Variant(state["bSensorA9"], ua.VariantType.Boolean))
            await tags["bSensorA7"].write_value(ua.Variant(state["bSensorA7"], ua.VariantType.Boolean))
            await tags["bSensorA5"].write_value(ua.Variant(state["bSensorA5"], ua.VariantType.Boolean))
            await tags["bSensorA4"].write_value(ua.Variant(state["bSensorA4"], ua.VariantType.Boolean))
            await tags["rShuttlePos"].write_value(ua.Variant(float(state["rShuttlePos"]), ua.VariantType.Float))
            await tags["bPartActive"].write_value(ua.Variant(state["bPartActive"], ua.VariantType.Boolean))
            await tags["bPartIsMetal"].write_value(ua.Variant(state["bPartIsMetal"], ua.VariantType.Boolean))
            await tags["bPartOnM1"].write_value(ua.Variant(state["bPartOnM1"], ua.VariantType.Boolean))
            await tags["rPartX"].write_value(ua.Variant(float(state["rPartX"]), ua.VariantType.Float))
            await tags["nTotalCount"].write_value(ua.Variant(state["nTotalCount"], ua.VariantType.Int32))
            await tags["nSortedACount"].write_value(ua.Variant(state["nSortedACount"], ua.VariantType.Int32))
            await tags["nSortedBCount"].write_value(ua.Variant(state["nSortedBCount"], ua.VariantType.Int32))

            await asyncio.sleep(0.35)


if __name__ == "__main__":
    asyncio.run(run_simulator())