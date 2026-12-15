from real.teach import setup_from_teach


def test_teach_builds_setup():
    s = setup_from_teach({"tray_r0": [0.19, 0.1, 0.03], "tray_r1": [0.2239, 0.1, 0.03], "tray_l0": [-0.19, 0.1, 0.03]},
                         square=0.0309, border=0.0235)
    assert abs(s["tray_pitch"] - 0.0339) < 1e-6
    assert abs(s["tray_gap"] - (0.19 - 4 * 0.0309 - 0.0235 - 0.01695)) < 1e-4 and not s["_warnings"]


def test_teach_warns_on_wrong_side():
    s = setup_from_teach({"tray_r0": [-0.05, 0.1, 0.0]})
    assert s["_warnings"]
