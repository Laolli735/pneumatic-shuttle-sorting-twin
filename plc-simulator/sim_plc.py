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
- 99 = ESTOP_FAULT (Emergency stop, shuttle fault, oversize jam, or mode conflict)
"""

import asyncio
import datetime
import ipaddress
import json
import os
import secrets
import socket
from dataclasses import dataclass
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


@dataclass
class ConveyorPart:
    id: int
    is_metal: bool
    x: float = 0.08
    on_m1: bool = False
    on_shuttle: bool = False
    oversized: bool = False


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

    INFEED_CLEARANCE_X = 0.28
    BELT_STEP_DX = 0.14

    def __init__(self) -> None:
        self.system_state: int = 0   # 0=IDLE, 10=AUTO_RUN, 20=MANUAL_MAINT, 99=ESTOP_FAULT
        self.auto_mode: bool = False
        self.auto_feed: bool = True
        self._auto_feed_cooldown: int = 0
        self._next_auto_metal: bool = True
        self.maint_mode: bool = False
        self.estop_active: bool = False
        self.shuttle_fault: bool = False
        self.oversize_jam: bool = False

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

        # Continuous positions (0.0 .. 1.0)
        self.shuttle_pos: float = 0.0   # 0.0 = at Conveyor 2 (home), 1.0 = at Conveyor 1 (A4)
        self.parts: list[ConveyorPart] = []
        self._next_part_id: int = 1
        self.step_seq: int = 0
        self.last_feed_accepted: bool = False

        # Counters (Box 1 = Plastic / sorted_a, Box 2 = Metal / sorted_b)
        self.total_count: int = 0
        self.box1_plastic: int = 0
        self.box2_metal: int = 0

    def can_spawn_at_infeed(self) -> bool:
        """Return True only when the A9 infeed zone on Conveyor 2 has no part blocking it."""
        return not any(
            (not p.on_m1) and (not p.on_shuttle) and (p.x < self.INFEED_CLEARANCE_X)
            for p in self.parts
        )

    def try_spawn_part(self, is_metal: bool, oversized: bool = False) -> bool:
        """Place a new part directly onto Conveyor 2 at Sensor A9 if the infeed zone is clear."""
        if not self.can_spawn_at_infeed():
            self.last_feed_accepted = False
        if cmd_toggle_auto_feed:
            self.auto_feed = not self.auto_feed
            return False
        part = ConveyorPart(id=self._next_part_id, is_metal=is_metal, x=0.08, oversized=oversized)
        self._next_part_id += 1
        self.parts.append(part)
        self.last_feed_accepted = True
        return True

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
        feed_oversized: bool = False,
        cmd_shuttle_fault: bool = False,
        cmd_repair_shuttle: bool = False,
        cmd_clear_jam: bool = False,
        cmd_toggle_auto_feed: bool = False,
    ) -> dict[str, int | float | bool | str]:
        self.last_feed_accepted = False
        if cmd_toggle_auto_feed:
            self.auto_feed = not self.auto_feed

        # Maintenance repair & jam-clearing actions
        if cmd_repair_shuttle:
            self.shuttle_fault = False
            self.shuttle_pos = 0.0
            self.v11_extend = False
            self.v12_retract = False
            for p in self.parts:
                if p.on_shuttle:
                    p.on_shuttle = False
                    p.x = 0.85

        if cmd_clear_jam:
            self.parts = [p for p in self.parts if not p.oversized]
            self.oversize_jam = False

        if cmd_shuttle_fault:
            self.shuttle_fault = True
            self.estop_active = True
            self.auto_mode = False
            self.maint_mode = False
            self.man_m1 = self.man_m2 = self.man_v11 = self.man_v12 = False

        if cmd_estop:
            self.estop_active = True
            self.auto_mode = False
            self.maint_mode = False
            self.man_m1 = self.man_m2 = self.man_v11 = self.man_v12 = False

        # Mechanical shuttle fault or oversize jam holds the fault state until repaired/cleared
        if self.shuttle_fault or self.oversize_jam:
            self.estop_active = True
            self.auto_mode = False
            self.system_state = 99
            self.m1_running = False
            self.m2_running = False
            self.v11_extend = False
            self.v12_retract = False
            self._update_sensors()
            return self._snapshot()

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
            self._update_sensors()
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
            self._update_sensors()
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

        # Automatic continuous feeding during AUTO_RUN when auto_feed is enabled
        if self.auto_mode and self.auto_feed and not (feed_metal or feed_plastic or feed_oversized):
            if self._auto_feed_cooldown > 0:
                self._auto_feed_cooldown -= 1
            elif self.can_spawn_at_infeed() and len(self.parts) < 3:
                if self.try_spawn_part(is_metal=self._next_auto_metal, oversized=False):
                    self._next_auto_metal = not self._next_auto_metal
                    self._auto_feed_cooldown = 4

        # Direct placement onto Conveyor 2 at Sensor A9 whenever infeed is clear
        if feed_oversized:
            self.try_spawn_part(is_metal=False, oversized=True)
        elif feed_metal:
            self.try_spawn_part(is_metal=True, oversized=False)
        elif feed_plastic:
            self.try_spawn_part(is_metal=False, oversized=False)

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

            remaining: list[ConveyorPart] = []
            for p in self.parts:
                if p.on_m1 and self.m1_running:
                    p.x = min(1.03, p.x + self.BELT_STEP_DX)
                elif (not p.on_m1) and self.m2_running:
                    p.x = min(1.0, p.x + self.BELT_STEP_DX)
                if 0.80 <= p.x <= 0.90 and not p.oversized:
                    p.on_m1 = self.shuttle_pos >= 0.8
                if p.x >= 1.0:
                    if p.on_m1:
                        self.box1_plastic += 1
                    else:
                        self.box2_metal += 1
                    self.total_count += 1
                else:
                    remaining.append(p)
            self.parts = remaining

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

        # Mode 10: Automatic Sequence (Multi-part Conveyor 2 -> Shuttle -> Conveyor 1)
        self.system_state = 10

        shuttle_part = next((p for p in self.parts if p.on_shuttle), None)
        m1_parts = [p for p in self.parts if p.on_m1 and not p.on_shuttle]
        m2_parts = sorted(
            [p for p in self.parts if (not p.on_m1) and (not p.on_shuttle)],
            key=lambda p: p.x,
            reverse=True,
        )

        # 1. Advance parts on Conveyor 1 (M1) at uniform belt speed
        if m1_parts:
            self.m1_running = True
            for p in m1_parts:
                p.x += self.BELT_STEP_DX
        else:
            self.m1_running = False

        # 2. Shuttle cycle (V11 extend -> transfer to M1 at A4 -> V12 retract home)
        if shuttle_part is not None:
            self.v11_extend = True
            self.v12_retract = False
            self.shuttle_pos = min(1.0, self.shuttle_pos + 0.35)
            self.step_seq = 30
            if self.shuttle_pos >= 1.0:
                shuttle_part.on_shuttle = False
                shuttle_part.on_m1 = True
                self.v11_extend = False
                self.m1_running = True
                self.step_seq = 40
        elif self.shuttle_pos > 0.0:
            self.v11_extend = False
            self.v12_retract = True
            self.shuttle_pos = max(0.0, self.shuttle_pos - 0.35)
            self.step_seq = 50
            if self.shuttle_pos <= 0.0:
                self.v12_retract = False
        else:
            self.v11_extend = False
            self.v12_retract = False

        # 3. Advance Conveyor 2 (M2) as a single rigid belt with uniform speed
        shuttle_busy = (shuttle_part is not None) or (self.shuttle_pos > 0.0) or self.v11_extend or self.v12_retract
        if m2_parts and not shuttle_busy:
            self.m2_running = True
            for p in m2_parts:
                next_x = p.x + self.BELT_STEP_DX

                if p.oversized and next_x >= 0.85:
                    # Oversized part jams at shuttle entrance -> halt entire line safely
                    p.x = 0.85
                    self.oversize_jam = True
                    self.estop_active = True
                    self.auto_mode = False
                    self.system_state = 99
                    self.m1_running = False
                    self.m2_running = False
                    self.step_seq = 99
                    break

                if (not p.is_metal) and next_x >= 0.85:
                    # Plastic part reaches Sensor A5 at shuttle home -> stop M2 and board shuttle
                    p.x = 0.85
                    p.on_shuttle = True
                    self.m2_running = False
                    self.step_seq = 30
                else:
                    p.x = next_x
                    if p.is_metal and p.x >= 0.55:
                        self.step_seq = 20
                    elif self.step_seq == 0:
                        self.step_seq = 10
        else:
            self.m2_running = False

        # 4. Collect parts that reached Box 1 (M1) or Box 2 (M2)
        still_active: list[ConveyorPart] = []
        for p in self.parts:
            if p.on_m1 and p.x >= 1.03:
                self.box1_plastic += 1
                self.total_count += 1
            elif (not p.on_m1) and (not p.on_shuttle) and (not p.oversized) and p.x >= 1.0:
                self.box2_metal += 1
                self.total_count += 1
            else:
                still_active.append(p)
        self.parts = still_active

        if not self.parts and self.shuttle_pos <= 0.0 and not self.oversize_jam:
            self.step_seq = 0

        self._update_sensors()
        return self._snapshot()

    def _update_sensors(self) -> None:
        self.sensor_a9 = any((not p.on_m1) and (not p.on_shuttle) and (0.04 <= p.x <= 0.18) for p in self.parts)
        self.sensor_a7 = any((not p.on_m1) and (not p.on_shuttle) and (0.50 <= p.x <= 0.62) for p in self.parts)
        self.sensor_a5 = any((not p.on_m1) and (0.80 <= p.x <= 0.90) for p in self.parts)
        self.sensor_a4 = self.shuttle_pos >= 0.95

    def _snapshot(self) -> dict[str, int | float | bool | str]:
        lead = self.parts[0] if self.parts else None
        parts_payload = [
            {
                "id": p.id,
                "is_metal": p.is_metal,
                "x": round(p.x, 3),
                "on_m1": p.on_m1,
                "on_shuttle": p.on_shuttle,
                "oversized": p.oversized,
            }
            for p in self.parts
        ]
        return {
            "nSystemState": self.system_state,
            "nStep": self.step_seq,
            "bAutoMode": self.auto_mode,
            "bAutoFeed": self.auto_feed,
            "bMaintMode": self.maint_mode,
            "bEStop": self.estop_active,
            "bShuttleFault": self.shuttle_fault,
            "bOversizeJam": self.oversize_jam,
            "bConveyor1_M1": self.m1_running,
            "bConveyor2_M2": self.m2_running,
            "bValveV11": self.v11_extend,
            "bValveV12": self.v12_retract,
            "bSensorA9": self.sensor_a9,
            "bSensorA7": self.sensor_a7,
            "bSensorA5": self.sensor_a5,
            "bSensorA4": self.sensor_a4,
            "rShuttlePos": round(self.shuttle_pos, 2),
            "bPartActive": lead is not None,
            "bPartIsMetal": lead.is_metal if lead else False,
            "bPartOnM1": lead.on_m1 if lead else False,
            "rPartX": round(lead.x, 2) if lead else 0.0,
            "sPartsJson": json.dumps(parts_payload),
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
        "bAutoFeed": await make_var("bAutoFeed", True, ua.VariantType.Boolean),
        "bMaintMode": await make_var("bMaintMode", False, ua.VariantType.Boolean),
        "bEStop": await make_var("bEStop", False, ua.VariantType.Boolean),
        "bShuttleFault": await make_var("bShuttleFault", False, ua.VariantType.Boolean),
        "bOversizeJam": await make_var("bOversizeJam", False, ua.VariantType.Boolean),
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
        "sPartsJson": await make_var("sPartsJson", "[]", ua.VariantType.String),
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
        "bCmdFeedOversized": await make_var("bCmdFeedOversized", False, ua.VariantType.Boolean),
        "bCmdShuttleFault": await make_var("bCmdShuttleFault", False, ua.VariantType.Boolean),
        "bCmdRepairShuttle": await make_var("bCmdRepairShuttle", False, ua.VariantType.Boolean),
        "bCmdClearJam": await make_var("bCmdClearJam", False, ua.VariantType.Boolean),
        "bCmdToggleAutoFeed": await make_var("bCmdToggleAutoFeed", False, ua.VariantType.Boolean),
    }

    writable_cmds = (
        "bCmdStart", "bCmdStop", "bCmdReset", "bSimFault",
        "bCmdMaintOn", "bCmdMaintOff",
        "bCmdManM1", "bCmdManM2", "bCmdManV11", "bCmdManV12",
        "bCmdFeedMetal", "bCmdFeedPlastic", "bCmdFeedOversized",
        "bCmdShuttleFault", "bCmdRepairShuttle", "bCmdClearJam", "bCmdToggleAutoFeed",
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
                feed_oversized=pulses["bCmdFeedOversized"],
                cmd_shuttle_fault=pulses["bCmdShuttleFault"],
                cmd_repair_shuttle=pulses["bCmdRepairShuttle"],
                cmd_clear_jam=pulses["bCmdClearJam"],
                cmd_toggle_auto_feed=pulses["bCmdToggleAutoFeed"],
            )

            await tags["nSystemState"].write_value(ua.Variant(state["nSystemState"], ua.VariantType.Int16))
            await tags["nStep"].write_value(ua.Variant(state["nStep"], ua.VariantType.Int16))
            await tags["bAutoMode"].write_value(ua.Variant(state["bAutoMode"], ua.VariantType.Boolean))
            await tags["bAutoFeed"].write_value(ua.Variant(state["bAutoFeed"], ua.VariantType.Boolean))
            await tags["bMaintMode"].write_value(ua.Variant(state["bMaintMode"], ua.VariantType.Boolean))
            await tags["bEStop"].write_value(ua.Variant(state["bEStop"], ua.VariantType.Boolean))
            await tags["bShuttleFault"].write_value(ua.Variant(state["bShuttleFault"], ua.VariantType.Boolean))
            await tags["bOversizeJam"].write_value(ua.Variant(state["bOversizeJam"], ua.VariantType.Boolean))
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
            await tags["sPartsJson"].write_value(ua.Variant(str(state["sPartsJson"]), ua.VariantType.String))
            await tags["nTotalCount"].write_value(ua.Variant(state["nTotalCount"], ua.VariantType.Int32))
            await tags["nSortedACount"].write_value(ua.Variant(state["nSortedACount"], ua.VariantType.Int32))
            await tags["nSortedBCount"].write_value(ua.Variant(state["nSortedBCount"], ua.VariantType.Int32))

            await asyncio.sleep(0.35)


if __name__ == "__main__":
    asyncio.run(run_simulator())