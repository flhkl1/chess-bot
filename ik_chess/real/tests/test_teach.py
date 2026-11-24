from real.teach import setup_from_teach


def test_teach_builds_setup():
    s = setup_from_teach({"clock_white": [0.15, 0.08, 0.04], "clock_black": [0.20, 0.081, 0.04],
                          "tray_r0": [0.19, 0.1, 0.03], "tray_r1": [0.2239, 0.1, 0.03], "tray_l0": [-0.19, 0.1, 0.03]},
                         square=0.0309, border=0.0235)
    assert s["clock_center"] == [0.175, 0.0805] and abs(s["button_dx"] - 0.025) < 1e-3
    assert abs(s["clock_yaw_deg"] - 1.15) < 0.1 and abs(s["tray_pitch"] - 0.0339) < 1e-6
    assert abs(s["tray_gap"] - (0.19 - 4 * 0.0309 - 0.0235 - 0.01695)) < 1e-4 and not s["_warnings"]


def test_teach_warns_on_wrong_side():
    s = setup_from_teach({"tray_r0": [-0.05, 0.1, 0.0]})
    assert s["_warnings"]
