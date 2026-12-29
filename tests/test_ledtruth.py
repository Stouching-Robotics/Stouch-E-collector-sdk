"""Light truth (LEDCAL2): the analysis must read the lamp out of pictures and
catch a pairing that is off by one pulse."""
import pytest

np = pytest.importorskip("numpy")

from collector.devices.fingertip import ledtruth as L  # noqa: E402

PERIOD = 33333


def test_word_matches_the_firmware_function():
    # reference values from the C function in the firmware patch, compiled on the host
    left = "".join(str(L.led_word(p, "left")) for p in range(1, 25))
    right = "".join(str(L.led_word(p, "right")) for p in range(1, 25))
    assert left == "023612471456311741406015"
    assert right == "461250464263110535551026"
    assert (L.led_word(1000000, "left"), L.led_word(4294967295, "left")) == (5, 2)
    assert (L.led_word(1000000, "right"), L.led_word(4294967295, "right")) == (5, 0)


def test_firmware_model_of_what_the_lamp_shows():
    n = 1000                       # step = (1000 >> 5) & 31 = 31 -> blue switches late
    for tau in (-10000, 0, 10000):
        assert L.shown_bit(n, tau, "left", 0, PERIOD) == L.led_bit(n, "left", 0)
    assert L.shown_bit(n, 17000, "left", 0, PERIOD) == L.led_bit(n + 1, "left", 0)
    assert L.shown_bit(n, -17000, "left", 0, PERIOD) == L.led_bit(n - 1, "left", 0)
    late = L.switch_offset_us(n, 2, PERIOD)
    assert late == (PERIOD // 32) * 31
    assert L.shown_bit(n, late + 10, "left", 2, PERIOD) == L.led_bit(n + 1, "left", 2)
    assert L.shown_bit(n, late - 10, "left", 2, PERIOD) == L.led_bit(n, "left", 2)
    # edge n-1 is in the same block: its switch came late too, so just before it
    # the lamp still shows the word of n-1
    assert L.shown_bit(n, late - PERIOD - 10, "left", 2, PERIOD) == L.led_bit(n - 1, "left", 2)


def scene(first_count, frames, tau_us, *, seed=0, exposure_us=1000, missing=()):
    """Two lamps in a 30x40 picture, with colour crosstalk, noise and a
    background; returns (pictures, triggers, true counts)."""
    rng = np.random.default_rng(seed)
    background = rng.integers(20, 90, size=(30, 40, 3)).astype(np.float64)
    mix = np.array([[150.0, 25.0, 10.0], [30.0, 140.0, 20.0], [15.0, 35.0, 120.0]])  # lamp -> planes
    spots = {"left": (8, 11), "right": (21, 30)}
    pictures, triggers, counts = [], [], []
    for i in range(frames):
        if i in missing:
            continue
        count = first_count + i
        picture = background + rng.normal(0, 3, size=background.shape)
        for side, (row, col) in spots.items():
            level = np.zeros(3)
            for channel in range(3):
                # average the lamp over the exposure window
                samples = [L.shown_bit(count, tau_us + t, side, channel, PERIOD)
                           for t in np.linspace(0, exposure_us, 5)]
                level += mix[channel] * np.mean(samples)
            picture[row, col] += level
            picture[row, col + 1] += level * 0.4
        pictures.append(np.clip(picture, 0, 255).astype(np.uint8))
        triggers.append(i + 1)
        counts.append(count)
    return np.stack(pictures), triggers, counts


@pytest.mark.parametrize("tau", [-9000, 1500, 6000])
def test_reads_the_pulse_number_and_the_exposure_position(tau):
    pictures, triggers, counts = scene(5000, 1100, tau)
    for side, spot in (("left", (8, 11)), ("right", (21, 30))):
        report = L.analyze(pictures, triggers, counts, side, period_us=PERIOD)
        assert report["passed"], report
        assert report["lamp_minus_collector"] == 0
        assert (report["lamp"]["row"], report["lamp"]["column"]) == spot
        assert report["frames_disagreeing"]["count"] == 0
        low, high = report["blue"]["exposure_after_edge_us"]
        assert report["blue"]["complete"]
        assert low - 600 <= tau <= high + 600, report["blue"]
        assert high - low <= 3 * PERIOD // 32


def test_catches_a_pairing_that_is_one_pulse_off():
    pictures, triggers, counts = scene(5000, 600, 1500)
    claimed = [c - 1 for c in counts]                 # collector pairs each frame one pulse early
    report = L.analyze(pictures, triggers, claimed, "left", period_us=PERIOD)
    assert not report["passed"]
    assert report["lamp_minus_collector"] == 1
    claimed = [c + 2 for c in counts]
    assert L.analyze(pictures, triggers, claimed, "right", period_us=PERIOD)["lamp_minus_collector"] == -2


def test_catches_a_slip_in_the_middle_of_a_recording():
    pictures, triggers, counts = scene(5000, 600, 1500)
    claimed = counts[:300] + [c + 1 for c in counts[300:]]   # from frame 300 on, off by one
    report = L.analyze(pictures, triggers, claimed, "left", period_us=PERIOD)
    assert not report["passed"]


def test_a_dropped_camera_frame_is_not_an_error():
    pictures, triggers, counts = scene(5000, 600, 1500, missing=(100, 101, 350))
    report = L.analyze(pictures, triggers, counts, "left", period_us=PERIOD)
    assert report["passed"] and report["frames_disagreeing"]["count"] == 0


def test_short_recording_reports_partial_blue_coverage():
    pictures, triggers, counts = scene(5000, 200, 1500)
    report = L.analyze(pictures, triggers, counts, "left", period_us=PERIOD)
    assert report["passed"]
    assert not report["blue"]["complete"] and report["blue"]["steps_seen"] < 32


def test_too_few_frames_is_refused():
    pictures, triggers, counts = scene(5000, 60, 1500)
    assert not L.analyze(pictures, triggers, counts, "left", period_us=PERIOD)["passed"]


def test_no_lamp_in_view_fails():
    rng = np.random.default_rng(1)
    pictures = rng.integers(20, 90, size=(400, 30, 40, 3)).astype(np.uint8)
    report = L.analyze(pictures, list(range(1, 401)), list(range(5000, 5400)), "left", period_us=PERIOD)
    assert not report["passed"]
