"""Soundtrack timing and levels (no GL, no rendering): event -> video-time mapping for every speed/interp mode, SFX synthesis, MIDI reader."""
import numpy as np

from ik_chess.audio import music, sfx


def ev(t, f, piece="w_N_1", sq="f3", arm=1):
    return dict(type=t, frame=f, piece=piece, sq=sq, arm=arm)


def test_video_time_normal_speed_and_speedup_and_lapse():
    idx = np.arange(100)
    assert sfx.video_time(50, idx, 2, 25) == 50 * 2 / 25          # 12.5 Hz trace, interp 2, 25 fps = real time
    assert sfx.video_time(50, idx, 1, 25) == 50 / 25              # interp 1 = 2x speed-up
    lap = np.arange(0, 100, 5)
    assert sfx.video_time(50, lap, 1, 25) == 10 / 25              # time-lapse: output frame position of the event
    assert sfx.video_time(150, idx, 2, 25) is None and sfx.video_time(-1, idx, 2, 25) is None


def test_clip_window_offsets_events():
    idx = np.arange(1000, 1200)
    assert sfx.video_time(1000, idx, 2, 25) == 0.0
    assert abs(sfx.video_time(1100, idx, 2, 25) - 8.0) < 1e-9


def test_cues_kinds():
    evs = [ev("grasp", 10), ev("release", 20), ev("release", 30, sq="tray:0:1"), ev("press", 40, piece=None, sq="button:w"), ev("announce", 50), ev("gesture_start", 60)]
    k = [c[1] for c in sfx.build_cues(evs, np.arange(100), 2, 25)]
    assert k == ["lift", "clack", "tray", "press", "chime", "no"]


def test_sfx_levels_and_size_variation():
    z = np.zeros((100, 12), np.float32)
    out = sfx.render_sfx([ev("release", 10), ev("press", 40)], z, np.arange(100), 2, 25, 8.0)
    assert out.shape == (8 * 48000, 2) and abs(20 * np.log10(np.abs(out).max()) - sfx.SFX_PEAK_DB) < 0.5
    p, k = sfx.clack(0), sfx.clack(3)
    assert np.abs(k).max() > np.abs(p).max() * 0.9            # king is not quieter than a pawn
    assert np.abs(sfx.clock_press()).max() > 0.3


def test_midi_and_ks_tuning():
    notes = music.read_midi(music.MIDI / "Chop-28-7.mid")
    assert len(notes) > 100 and notes[-1][0] > 20
    x = music.ks_note(57, 0)[4800:4800 + 96000]
    X = abs(np.fft.rfft(x * np.hanning(len(x))))
    fr = np.fft.rfftfreq(len(x), 1 / 48000)
    best = max(np.arange(198, 242, 0.1), key=lambda f: sum(X[np.argmin(abs(fr - f * h))] for h in range(1, 6)))
    assert abs(1200 * np.log2(best / 220)) < 10


def _sample_inputs():
    import pytest
    from ik_chess.audio import mix
    if not all((music.CACHE / f"{n}.wav").exists() for n in music.PLAYLIST[:1]):
        pytest.skip("music cache not built (python -m ik_chess.audio.music build, through dibs)")
    npz = music.HERE.parents[1] / "demos" / "az_full.trace.npz"
    if not npz.exists():
        pytest.skip("demo trace missing")
    return mix, str(npz), np.arange(3179, 3179 + 250)


def test_master_true_peak_and_music_under_effects():
    mix, npz, idx = _sample_inputs()
    m = mix.soundtrack(npz, idx, 2, 25)
    assert -2.0 <= mix.true_peak_dbtp(m) <= -1.0
    mus = mix.soundtrack(npz, idx, 2, 25, effects=False, master=False)
    fx = mix.soundtrack(npz, idx, 2, 25, music=False, master=False)
    assert 20 * np.log10(np.abs(mus).max()) <= 20 * np.log10(np.abs(fx).max()) - 15       # music bed peak >= 15 dB under the effects peak


def _lum(c):
    c = np.asarray(c, float) / 255.0
    c = np.where(c <= 0.03928, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)
    return 0.2126 * c[..., 0] + 0.7152 * c[..., 1] + 0.0722 * c[..., 2]


def test_caption_legible_without_a_box():
    """1080p caption over light wood and over the pearl arm: the text fill stays >= 7:1 against its own dark outline ring, there is no
    background box (pixels away from the text are untouched), and the font is ~2 % of the frame height."""
    import cv2
    from ik_chess.record import draw_caption
    lines = ["AlphaZero - Stockfish 8, 2017  |  Move 9. O-O   (White: AlphaZero)", "Gripper friction 0.3 (realistic)"]
    blank = np.zeros((1080, 1920, 3), np.uint8)
    draw_caption(blank, lines)
    fill = blank.min(2) >= 200
    ys = np.flatnonzero(fill.any(1))
    assert 0.015 * 1080 < (ys.max() - ys.min()) / 2 < 0.04 * 1080       # two lines, each about 2 % of the frame
    ring = cv2.dilate(fill.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool) & ~fill
    for name, bg in (("light wood", (222, 184, 135)), ("pearl arm", (236, 232, 222)), ("pale wood", (240, 215, 170))):
        img = np.full((1080, 1920, 3), bg, np.uint8)
        draw_caption(img, lines)
        far = np.ones(img.shape[:2], bool); far[:200, :1400] = False
        assert (img[far] == np.array(bg)).all(), "no box: nothing may change away from the text"
        lf, lr = _lum(img[fill]).mean(), np.median(_lum(img[ring]))
        assert (lf + 0.05) / (lr + 0.05) >= 7, (name, lf, lr)


def test_videos_are_silent_by_default():
    """User rule (2026-11-22): demo videos are SILENT unless audio is asked for: no music, no sound effects. The options stay available, off by default."""
    import inspect
    from pathlib import Path

    from ik_chess.record import render_trace
    d = {k: v.default for k, v in inspect.signature(render_trace).parameters.items()}
    assert d["audio"] is False and d["music"] is False and d["effects"] is False
    src = (Path(__file__).resolve().parents[1] / "scripts" / "real_highlights.py").read_text()
    assert 'spec.get("audio", False)' in src, "real_highlights must be silent unless the spec says audio: true"
