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
