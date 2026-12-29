import pytest

termios = pytest.importorskip("termios", reason="Linux USB re-enumeration error handling")

from tools import glove_ota


def test_status_probe_retries_usb_reenumeration_io_error(monkeypatch):
    def disconnected(_):
        raise termios.error(5, "Input/output error")
    monkeypatch.setattr(glove_ota, "status", disconnected)
    assert glove_ota._try_status("2071376F3032") is None
    expected = {"serial": "2071376F3032", "version": "2.0.61", "status": "GLEDCAL1 LEFT"}
    monkeypatch.setattr(glove_ota, "status", lambda _: expected)
    assert glove_ota._try_status("2071376F3032") == expected
