import importlib.util
from pathlib import Path
from unittest.mock import AsyncMock, patch

from fastapi.testclient import TestClient

spec = importlib.util.spec_from_file_location(
    "scada_app", Path(__file__).resolve().parents[1] / "web-scada" / "app.py"
)
scada_app = importlib.util.module_from_spec(spec)
spec.loader.exec_module(scada_app)

client = TestClient(scada_app.app)


def test_serve_hmi_html():
    res = client.get("/")
    assert res.status_code == 200
    assert "PAINEILMAKELKKA-LAJITTELULINJA" in res.text


def test_reject_invalid_command():
    res = client.post("/api/command", json={"command": "INVALID_CMD"})
    assert res.status_code == 400


def test_send_valid_start_command():
    with patch.object(scada_app, "write_plc_command", new_callable=AsyncMock) as mock_write:
        res = client.post("/api/command", json={"command": "START"})
        assert res.status_code == 200
        assert res.json()["tag"] == "bCmdStart"
        mock_write.assert_awaited_once_with("bCmdStart", True)

def test_repair_shuttle_requires_maintenance_role(monkeypatch):
    async def fake_write(tag_name: str, value: bool = True):
        return None
    import sys; target_mod = next(m for m in sys.modules.values() if hasattr(m, "write_plc_command")); monkeypatch.setattr(target_mod, "write_plc_command", fake_write)
    res_op = client.post("/api/command", json={"command": "REPAIR_SHUTTLE", "role": "operator"})
    assert res_op.status_code == 403

    res_maint = client.post("/api/command", json={"command": "REPAIR_SHUTTLE", "role": "maintenance"})
    assert res_maint.status_code == 200
    assert res_maint.json()["tag"] == "bCmdRepairShuttle"
