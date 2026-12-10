"""Regresión del voto de color con pies BEV sintéticos del gemelo."""

import math

import pytest

from pure_pursuit import digital_map as dm, route_mode


def _observe(world, color, true_pose, heading):
    """Invierte la proyección del centro de una lata al pie en el BEV."""
    h = math.radians(heading)
    dx, dy = world[0] - true_pose[0], world[1] - true_pose[1]
    fwd = dx * math.sin(h) + dy * math.cos(h)
    lat = dx * math.cos(h) - dy * math.sin(h)
    ray = math.hypot(fwd - dm._CAM_AHEAD_MM, lat)
    fwd -= dm._FOOT_TO_CENTER_MM * (fwd - dm._CAM_AHEAD_MM) / ray
    lat -= dm._FOOT_TO_CENTER_MM * lat / ray
    return (
        dm.C.ROBOT_BEV_X + lat / dm.C.MM_PER_PX,
        dm.C.ROBOT_BEV_Y - (fwd - dm._BEV_AHEAD_MM) / dm.C.MM_PER_PX,
        color,
    )


@pytest.fixture
def track(monkeypatch):
    monkeypatch.setattr(dm.C, "DIGITAL_MAP_DIRECTION", "CW")
    monkeypatch.setattr(dm.C, "DIGITAL_MAP_PARKING", "N")
    monkeypatch.setattr(dm.C, "DIGITAL_MAP_SEED_CONFIRMED", False, raising=False)
    m = dm.DigitalMap()
    m.section, m._tc, m.in_stall = "W", 3, False
    m._deferred = None
    m.pose_xy, m._view_heading = (-900.0, -1050.0), 0.0
    return m


@pytest.mark.parametrize("protected, expected", [(False, "Red"), (True, "Green")])
@pytest.mark.parametrize("heading", [0.0, 24.0])
def test_red_from_other_row_does_not_replace_green(monkeypatch, track, protected, expected, heading):
    monkeypatch.setattr(dm.C, "DIGITAL_MAP_RECHECK_COLOR", protected)
    key = ("W", "T2")
    green = _observe(track._seat_xy(*key), "Green", track.pose_xy, track._view_heading)
    for _ in range(12):
        track._vote([green])
    assert track.confirmed[key] == "Green"

    # La pose estimada sale de la curva corrida 110 mm hacia dentro.
    # El rojo de T4 cae entre filas tanto de frente como todavía en ángulo.
    track._view_heading = heading
    red = _observe(track._seat_xy("W", "T4"), "Red", (-1010.0, -1050.0), heading)
    for _ in range(18):
        track._vote([red])
    assert track.confirmed[key] == expected


def test_close_votes_can_correct_color_once_per_frame(monkeypatch, track):
    monkeypatch.setattr(dm.C, "DIGITAL_MAP_RECHECK_COLOR", True)
    key = ("W", "T2")
    center = track._seat_xy(*key)
    green = _observe(center, "Green", track.pose_xy, track._view_heading)
    red = _observe(center, "Red", track.pose_xy, track._view_heading)
    for _ in range(12):
        track._vote([green])
    for _ in range(13):
        track._vote([red, red])
    assert track.confirmed[key] == "Green"
    track._vote([red])
    assert track.confirmed[key] == "Red"


def test_x_seat_released_when_other_color_seen_on_t_seat(monkeypatch, track):
    """orillas368: el rojo quedó en W/X1 y la carta tiraba el verde de W/T2 para siempre."""
    monkeypatch.setattr(dm.C, "DIGITAL_MAP_RECHECK_COLOR", False)
    track._frozen = lambda: True
    track.confirmed[("W", "X1")] = "Red"
    green = _observe(track._seat_xy("W", "T2"), "Green", track.pose_xy, track._view_heading)
    for _ in range(12):
        track._vote([green])
    assert ("W", "X1") not in track.confirmed
    assert track.confirmed.get(("W", "T2")) == "Green"


@pytest.mark.parametrize("source,target", [("T1", "T3"), ("T2", "T4")])
def test_confirmed_row_requires_repeated_close_observations(monkeypatch, track, source, target):
    monkeypatch.setattr(dm.C, "DIGITAL_MAP_ROW_MOVE_FRAMES", 10)
    old, new = ("W", source), ("W", target)
    track.confirmed[old] = "Red"
    target_x, target_y = track._seat_xy(*new)
    for i in range(9):
        track._vote_frame = i + 1
        # Detecciones duplicadas en un cuadro siguen siendo una observación.
        for _ in range(2):
            assert track._stick_seat("W", target, "Red", target_x, target_y, strong=True) == source
    assert track.confirmed == {old: "Red"}

    # Si pasan cuadros sin corroborar, empieza una secuencia nueva.
    track._vote_frame += 5
    assert track._stick_seat("W", target, "Red", target_x, target_y, strong=True) == source
    for _ in range(8):
        track._vote_frame += 1
        assert track._stick_seat("W", target, "Red", target_x, target_y, strong=True) == source
    track._vote_frame += 1
    assert track._stick_seat("W", target, "Red", target_x, target_y, strong=True) == target
    assert track.confirmed == {new: "Red"}


def test_first_confirmation_keeps_existing_latency(track):
    key = ("W", "T2")
    green = _observe(track._seat_xy(*key), "Green", track.pose_xy, track._view_heading)
    for _ in range(dm.C.DIGITAL_MAP_CONFIRM_VOTES):
        track._vote([green])
    assert track.confirmed[key] == "Green"


def test_row_promotion_cannot_bypass_repeated_evidence(monkeypatch, track):
    monkeypatch.setattr(dm.C, "DIGITAL_MAP_ROW_MOVE_FRAMES", 10)
    old, new = ("W", "T2"), ("W", "T4")
    track.confirmed[old] = "Red"
    track._best[new] = 60.0
    track._votes[new] = {"Red": 0, "Green": 20}
    for frame in range(1, 10):
        track._vote_frame = frame
        track._keep_closer_row("W", "T4", "Green", 60.0)
        assert track.confirmed == {old: "Red"}

    track._vote_frame = 10
    track._keep_closer_row("W", "T4", "Green", 60.0)
    assert track.confirmed == {new: "Green"}
@pytest.mark.parametrize("weak_mm, confirmed", [(0.0, False), (650.0, True)])
def test_weak_seat_seen_close_confirms(monkeypatch, track, weak_mm, confirmed):
    """orillas563: E/T4 visto desde N (rumbo 90°, 300-600 mm) caía a <100 mm del asiento y nunca confirmaba."""
    monkeypatch.setattr(dm.C, "DIGITAL_MAP_WEAK_NEAR_MM", weak_mm)
    track.section, track._tc = "N", next(t for t in range(12) if track.section_of(t) == "N" and track.section_of(t + 1) == "E")
    track.pose_xy, track._view_heading = (700.0, 760.0), 95.0
    green = _observe(track._seat_xy("E", "T4"), "Green", track.pose_xy, track._view_heading)
    for _ in range(6):
        track._vote([green])
    assert (track.confirmed.get(("E", "T4")) == "Green") is confirmed


@pytest.mark.parametrize("n_conf, released", [(0, False), (5, True)])
def test_far_t_released_when_same_color_seen_close_on_x(monkeypatch, track, n_conf, released):
    """orillas833: el rojo de E/X1 visto a 1.5 m girando quedó en E/T3; la carta tiraba las vistas cercanas de X1."""
    monkeypatch.setattr(dm.C, "DIGITAL_MAP_RECHECK_COLOR", False)
    monkeypatch.setattr(dm.C, "DIGITAL_MAP_CARD_CONFLICT_N", n_conf)
    track._frozen = lambda: True
    track.section, track._view_heading = "E", 180.0
    track.pose_xy = (900.0, 700.0)   # en E, de frente, X1 a ~700 mm
    track.confirmed[("E", "T3")] = "Red"
    red = _observe(track._seat_xy("E", "X1"), "Red", track.pose_xy, track._view_heading)
    for _ in range(12):
        track._vote([red])
    assert (("E", "T3") in track.confirmed) is not released
    if released:
        assert track.confirmed.get(("E", "X1")) == "Red"


@pytest.mark.parametrize("fix, expected", [(False, "T4"), (True, "T2")])
def test_next_section_row_fixed_by_close_median(monkeypatch, fix, expected):
    """orillas976: E/T2 rojo confirmado en E/T4 a 1.36 m desde N; de cerca se corrige aunque el carro siga en N."""
    import json, os
    cfg = json.load(open(os.path.join(os.path.dirname(dm.__file__), "carrera.json"), encoding="utf-8"))
    for k, v in cfg.items():
        if k.startswith("DIGITAL_MAP_"):
            monkeypatch.setattr(dm.C, k, v, raising=False)
    if not fix:
        monkeypatch.setattr(dm.C, "DIGITAL_MAP_ROW_MOVE_NEXT", False)
        monkeypatch.setattr(dm.C, "DIGITAL_MAP_ROW_MEDIAN_MAX_MM", None)
    monkeypatch.setattr(dm.C, "DIGITAL_MAP_DIRECTION", "CW")
    monkeypatch.setattr(dm.C, "DIGITAL_MAP_PARKING", "W")
    monkeypatch.setattr(dm.C, "DIGITAL_MAP_SEED_CONFIRMED", False, raising=False)
    m = dm.DigitalMap()
    m.section, m._tc, m.in_stall, m._deferred = "N", 1, False, None
    # Lejos, girando hacia E: cae en la fila de afuera.
    m.pose_xy, m._view_heading = (-110.0, 1220.0), 135.0
    far = _observe(m._seat_xy("E", "T4"), "Red", m.pose_xy, m._view_heading)
    for _ in range(6):
        m._vote([far])
    assert m.confirmed.get(("E", "T4")) == "Red"
    # De cerca (<1 m), todavía en N: la lata está en E/T2.
    m.pose_xy, m._view_heading = (245.0, 740.0), 128.0
    near = _observe(m._seat_xy("E", "T2"), "Red", m.pose_xy, m._view_heading)
    for _ in range(25):
        m._vote([near])
    assert m.confirmed.get(("E", expected)) == "Red"
    other = "T2" if expected == "T4" else "T4"
    assert ("E", other) not in m.confirmed


def test_row_unsure_until_close_readings(monkeypatch):
    """orillas987/988: sin lecturas cercanas la fila no se sabe -> row_candidates da las dos."""
    import json, os
    cfg = json.load(open(os.path.join(os.path.dirname(dm.__file__), "carrera.json"), encoding="utf-8"))
    for k, v in cfg.items():
        if k.startswith("DIGITAL_MAP_"):
            monkeypatch.setattr(dm.C, k, v, raising=False)
    monkeypatch.setattr(dm.C, "DIGITAL_MAP_DIRECTION", "CW")
    monkeypatch.setattr(dm.C, "DIGITAL_MAP_PARKING", "W")
    m = dm.DigitalMap()
    m.section, m._tc, m.in_stall, m._deferred = "N", 1, False, None
    m.pose_xy, m._view_heading = (-110.0, 1220.0), 135.0
    far = _observe(m._seat_xy("E", "T4"), "Red", m.pose_xy, m._view_heading)
    for _ in range(6):
        m._vote([far])
    assert sorted(m.row_candidates("E", "T4", "Red", 150.0)) == ["T2", "T4"]
    m.pose_xy, m._view_heading = (245.0, 740.0), 128.0
    near = _observe(m._seat_xy("E", "T2"), "Red", m.pose_xy, m._view_heading)
    for _ in range(25):
        m._vote([near])
    assert m.row_candidates("E", "T2", "Red", 150.0) == ["T2"]


@pytest.fixture
def mapa_ccw(monkeypatch):
    import json
    from pathlib import Path

    cfg = json.loads(Path(dm.__file__).with_name("carrera.json").read_text())
    for key, value in cfg.items():
        if key.startswith("DIGITAL_MAP_") and hasattr(dm.C, key):
            monkeypatch.setattr(dm.C, key, value)
    monkeypatch.setattr(dm.C, "DIGITAL_MAP_DIRECTION", "CCW")
    monkeypatch.setattr(dm.C, "DIGITAL_MAP_PARKING", "W")
    mapping = dm.DigitalMap()
    mapping.in_stall, mapping._deferred = False, None
    return mapping


def _replay_red(mapping, samples):
    for pose, heading, world in samples:
        mapping.pose_xy, mapping._view_heading = pose, heading
        mapping._vote([_observe(world, "Red", pose, heading)])


@pytest.mark.parametrize("limit, expected", [(None, {("N", "T2"), ("N", "T4")}), (1400, set())])
def test_1110_weak_cross_votes_do_not_create_a_t_obstacle(monkeypatch, mapa_ccw, limit, expected):
    monkeypatch.setattr(dm.C, "DIGITAL_MAP_WEAK_MAX_MM", limit)
    mapa_ccw.section, mapa_ccw._tc = "E", 2
    _replay_red(mapa_ccw, [((1159, 613), 322, (-365, 1346)), ((1144, 634), 316, (-389, 1292))])
    count = mapa_ccw._votes.get(("N", "T4"), {}).get("Red", 0)
    provisional = {("N", "T4"): "Red"} if count >= dm.C.ROUTE_PROVISIONAL_VOTES else {}
    _, planned = route_mode.RouteMode()._half_seen(mapa_ccw, {}, set(), provisional, set())
    assert planned == expected
    _replay_red(mapa_ccw, [((1094, 681), 296, (-2, 1155)), ((1064, 696), 291, (0, 1110)),
                           ((1044, 704), 289, (-27, 1105))])
    assert mapa_ccw.confirmed == {("N", "X2"): "Red"}


def test_1101_real_t_survives_range_gate(monkeypatch, mapa_ccw):
    monkeypatch.setattr(dm.C, "DIGITAL_MAP_WEAK_MAX_MM", 1400)
    mapa_ccw.section, mapa_ccw._tc = "S", 1
    _replay_red(mapa_ccw, [((-517, -1260), 98, (860, -586)), ((-487, -1265), 95, (895, -531)),
                           ((-204, -1258), 80, (905, -475))])
    assert mapa_ccw._votes[("E", "T1")]["Red"] == 3
    assert not mapa_ccw.confirmed
    _replay_red(mapa_ccw, [((692, -1184), 55, (966, -575))])
    assert mapa_ccw.confirmed == {("E", "T1"): "Red"}
