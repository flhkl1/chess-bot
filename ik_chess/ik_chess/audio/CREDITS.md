# Audio credits and licences

Nothing here is a recording of a performance. No Spotify, YouTube or other commercial audio was downloaded or used.

## Sound effects (`sfx.py`)
Synthesised procedurally with numpy/scipy (damped sinusoid modes, filtered noise). No samples. Original work by this repository, same
licence as the repository. Effects: wooden clack by piece size, lift rustle, felt tray drop, clock click, j'adoube chime, "no" cue,
joint-speed servo whir.

## Music (`music.py`, `midi/`)
Public-domain compositions by Frederic Chopin (1810-1849), from the Mutopia Project (https://www.mutopiaproject.org), whose typesettings
of these pieces are marked **Public Domain** on their listing pages. Only the MIDI exported from each score is used (no performance data).
It is arranged for guitar (folded into E2-D6, chords thinned to 4 strings, strummed) and rendered by our own Karplus-Strong plucked-string
synthesiser. The rendered audio is generated into `~/.cache/ik_chess_audio/` and is not committed.

| File (midi/) | Piece | Mutopia page | Licence |
|---|---|---|---|
| Chop-28-4.mid | Prelude Op. 28 No. 4 | piece-info.cgi?id=468 | Public Domain |
| w10-h-moll-cfi.mid | Waltz Op. 69 No. 2 (B minor) | piece-info.cgi?id=511 | Public Domain |
| Chop-28-7.mid | Prelude Op. 28 No. 7 | piece-info.cgi?id=470 | Public Domain |
| chopin-op-25-01.mid | Etude Op. 25 No. 1 (Aeolian Harp) | piece-info.cgi?id=489 | Public Domain |
| Chop-28-15.mid | Prelude Op. 28 No. 15 (Raindrop) | piece-info.cgi?id=471 | Public Domain |
| TroisNouvellesEtudes_Chopin_n1.mid | Trois Nouvelles Etudes No. 1 (F minor) | piece-info.cgi?id=1895 | Public Domain |
| Chop-28-20.mid | Prelude Op. 28 No. 20 | piece-info.cgi?id=472 | Public Domain |
| chopin_prelude_op45.mid | Prelude Op. 45 | piece-info.cgi?id=1776 | Public Domain |
| Chop-28-6.mid | Prelude Op. 28 No. 6 | piece-info.cgi?id=469 | Public Domain |
| chopin-op-10-09-wfi.mid | Etude Op. 10 No. 9 (F minor) | piece-info.cgi?id=484 | Public Domain |

Files are at `https://www.mutopiaproject.org/ftp/ChopinFF/<area>/<name>/<name>.mid` (listing: `cgibin/make-table.cgi?Composer=ChopinFF`,
fetched 2026-11-19). Pieces from the usual "Chopin Guitar" playlists whose Mutopia typesettings are **not** public domain were skipped:
Nocturne Op. 9 No. 2 (CC BY-SA 3.0), Preludes Op. 28 Nos. 1-3 etc. (CC BY-SA). Waltz Op. 64 No. 2, Waltz Op. 69 No. 1, Mazurkas Op. 17 No. 4 and Op. 67 No. 4 and the C-sharp-minor Nocturne were not in the Mutopia Chopin listing (fetched that day) under any licence. Add more by dropping a PD `.mid` into `midi/` and listing it in `music.PLAYLIST`.

## Levels
Each track is normalised to -35 LUFS integrated (ITU-R BS.1770 via ffmpeg `ebur128`); sound-effect peaks are -8 dBFS. The servo whir is
at most -38 dBFS.

## Python packages
numpy, scipy and ffmpeg only (all already in the shared venv); nothing extra was installed.

## Real recordings (real_highlights reels, 2026-11-21)
- "Prelude in A Major" (Chopin, Op. 28 No. 7), solo guitar, performed by Mark Bodino, album "Classical Guitar Works". Licence: Creative Commons Attribution 3.0 (CC BY 3.0), https://creativecommons.org/licenses/by/3.0/. Source: https://archive.org/details/pandacd-5135-classical-guitar-works (also Jamendo album 170782).
- Other guitar Chopin found and NOT used: Ed Chang, "Chopin (Selections arranged for Acoustic Guitar)" (CC BY 3.0, https://archive.org/details/ChopinselectionsArrangedForAcousticGuitar): a SynthFont rendering of MIDI, not a recording.
