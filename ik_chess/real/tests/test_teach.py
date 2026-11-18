from real.teach import setup_from_teach


def test_teach_builds_setup():
    s = setup_from_teach({"clock_white": [-0.026, 0.08, 0.04], "clock_black": [0.026, 0.081, 0.04],
                          "tray_r0": [0.17, 0.14, 0.03], "tray_r1": [0.2033, 0.14, 0.03], "tray_l0": [-0.171, 0.14, 0.03]})
    assert s["clock_center"] == [0.0, 0.0805] and abs(s["button_dx"] - 0.026) < 1e-9
    assert s["tray_x0"] == 0.17 and abs(s["tray_pitch"] - 0.0333) < 1e-9 and not s["_warnings"]


def test_teach_warns_on_wrong_side():
    s = setup_from_teach({"clock_white": [0.03, 0.08, 0], "clock_black": [-0.03, 0.08, 0]})
    assert s["_warnings"]
