import pytest

from collector.core.profile import Settings
from collector.devices import replay, sim
from collector.devices.decxin import sim as decxin_sim


def raw_session(*args,**kwargs):
    """Legacy protocol tests explicitly exercise the SDK raw episode contract."""
    from collector.core.session import run_session
    kwargs.setdefault('storage',{'format':'raw'})
    return run_session(*args,**kwargs)


@pytest.fixture(autouse=True)
def _reset_sync_line():
    sim.PULSING.clear(); replay.SOURCE_RUNNING.clear(); sim.PULSE_EDGES_US.clear()
    decxin_sim.reset()
    yield
    sim.PULSING.clear(); replay.SOURCE_RUNNING.clear()


@pytest.fixture
def fast():
    """Short timings so the simulated sessions finish quickly."""
    return Settings(quiet_s=0.15, drain_s=0.15, first_packet_timeout_s=2.0,
                    no_data_timeout_s=1.0, flush_interval_s=0.05)


@pytest.fixture
def quiet_log():
    lines = []
    return lines.append
