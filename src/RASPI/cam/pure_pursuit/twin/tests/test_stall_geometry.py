"""El campo físico del SIL usa las medidas elegidas al construir el cajón."""
import pytest

from pure_pursuit import config
from pure_pursuit import wro_field as field


@pytest.mark.parametrize("direction", ["CW", "CCW"])
@pytest.mark.parametrize("factory", ["layout", "random"])
@pytest.mark.parametrize(
    ("profile", "override_gap", "override_tail", "gap", "tail"),
    [
        (False, None, None, 264, 5),
        (True, None, None, 284, 39),
        (True, "300", "40", 300, 40),
    ],
)
def test_physical_stall(monkeypatch, direction, factory, profile, override_gap, override_tail, gap, tail):
    for name, value in (
        ("TWIN_PARK_REAL", "1" if profile else None),
        ("TWIN_PARK_GAP_MM", override_gap),
        ("TWIN_STALL_TAIL_MM", override_tail),
        ("TWIN_STALL_SIDE_MM", None),
    ):
        if value is None:
            monkeypatch.delenv(name, raising=False)
        else:
            monkeypatch.setenv(name, value)
    if factory == "layout":
        track = field.layout_field(f"{direction} W 1250 N/T1:R")
    else:
        monkeypatch.setenv("TWIN_FIELD_DIR", direction)
        track = field.randomize(1, start="cajon", park_pos=1250)

    section = track.parking_section
    first, second = [
        [field.world_to_section(section, *p)[1] for p in box] for box in track.barriers
    ]
    low, high = max(first), min(second)
    assert min(first) == pytest.approx(1250)
    assert high - low == pytest.approx(gap)
    _, axle = field.world_to_section(section, track.start_x, track.start_y)
    rear = config.REAR_OVERHANG_MM
    clearance = axle - rear - low if direction == "CW" else high - axle - rear
    assert clearance == pytest.approx(tail)
    assert field.PARK_GAP_MM == pytest.approx(264)
