import json, re, glob, os
R="/home/andrew/berkeley/cs180/final_project/chess-bot-metrology/"
tables=open("docs_tables.md").read()
dec=""
decf=sorted(glob.glob("dec/*.json"))
decf=[f for f in decf if not f.endswith("bias_final.json") and not f.endswith("bias_partial.json")]
if decf:
    rows=["| set | case | truth plan (clearance mm) | plan from the estimate (clearance mm, planned) | same plan checked on the TRUE set (mm) | verdict |","|---|---|---|---|---|---|"]
    na=nd=nf=n=0
    for f in decf:
        d=json.load(open(f))
        if "cases" not in d: continue
        for k,c in d["cases"].items():
            n+=1; na+=c["agree"]; nd+=c["danger"]; nf+=c["false_alarm"]
            v="agree" if c["agree"] else ("DANGER" if c["danger"] else ("false alarm" if c["false_alarm"] else "differs"))
            fm=lambda x:"none" if x is None else f"{x:.2f}"
            rows.append(f"| {d['set']}{' (king floor)' if 'kf' in os.path.basename(f) else ''} | {k} | {fm(c['truth_clear_mm'])} | {fm(c['est_clear_mm'])} | {fm(c['est_plan_true_clear_mm'])} | {v} |")
    dec=f"**Decisions made from the estimated profile ({n} cases): {na} agree with the true set, {nd} dangerous, {nf} false alarms.**\n\n"+"\n".join(rows)+"\n\nOnly fide_c02 finished (its run predates the king floor; a re-run with the king floor is queued as fide_c02_kf): uscf_regulation, dubrovnik_375 and dgt_plastic_95 (and a k = 0 variant) are queued on dibs behind other agents' planner jobs (start estimates 16:30-18:20); run `metrology_decision.py` (two phases, one MuJoCo world each, 1.6 GB) to add them. The estimate was inflated by 2.1 sigma and bias-corrected, so it is conservative (king 114 mm vs 95 true): agreement says the inflation does not make the planner refuse, and the true clearance of the estimated plan (3.4-6.3 mm) says it is safe. It does NOT yet say what happens on sets where the true castling is marginal.\n"
else:
    dec="Planner decisions (est vs true profile): not run yet.\n"
extra=open("docs_extra.md").read() if os.path.exists("docs_extra.md") else ""
body=f"""## Results & presentation

- Deck (committed, overview `01_overview.png`): [results/scene_metrology/feh/](../results/scene_metrology/feh/); open it with `cd results/scene_metrology/feh && feh --caption-path captions --scale-down --auto-zoom -g 2300x1450 --sort name *.png`.
- Issue [#90](https://github.com/flhkl1/chess-bot/issues/90), PR #98. Tests: `tests/test_scene_metrology.py` (geometry, no MuJoCo). Entry in [RESULTS.md](../RESULTS.md).
- Reproduce: `ik_chess/scripts/metrology_render.py` (MuJoCo + EGL, through dibs) saves cases; `metrology_eval.py` estimates and scores them (CPU, dibs); `metrology_report.py` aggregates and calibrates sigma; `metrology_decision.py` compares planner decisions; `metrology_deck.py` builds the slides.

{tables}

### What the numbers say
- **The board** is measured well on every board where the frame differs from the table: square size 0.2 mm, thickness 0.1 mm, surface height 0.2 mm (the wall measurement replaces the corner-only height, which is 1.7 mm median / 4 mm 95th with the estimated calibration), border 1.0 mm median. It fails, and says so, on a frame the colour of the table (border `null`, the planner and the advice assume 50 mm) and on a black wall under a black frame (thickness flagged unreliable, the corner height is kept).
- **Joint silhouette fit versus the naive estimators (heights, median / 95th percentile, mm, A / B / joint)**: the joint fit has by far the best 95th percentile for every type (king 15 vs 37 / 47, rook 2.4 vs 17 / 36, pawn 5.0 vs 20 / 47) and the best median for king, rook and pawn (2.9 / 1.3 / 3.6 vs A 10.6 / 7.6 / 8.4), but NOT for queen (4.5 vs A 3.5) and knight (5.1 vs A 2.6), where the single-view axis top has the lower median and a much worse tail, and it ties for the bishop (2.2 vs 2.6). The cap bias of A and the merged neighbours of both views wreck a per-piece top in the tail, while shared per-type profiles over 32 pieces and two views absorb them. Method B (height and cap radius from the two elevations) is the worst: it solves a difference of two noisy numbers.
- **Radii and heights are biased low by ~1-2 mm**, the safe direction for nothing (a collision model that is too thin). The bias is the same sign in almost every cell, so a bias table fitted on half of the scenes and applied to the other half cuts the median error to 0.3-0.4 mm for the max radius of rook, bishop, king, pawn and to 0.7-0.9 mm for the rook / bishop / knight height (columns on the right). The bias file ships with the code (`bias.json`) and `build_profile` applies it (and the king floor below) to the profile it writes, flagging `meta.corrections`; the sigmas are the fit sigma plus the bench floors.
- **What is NOT good enough**: the king height 95th percentile (11-15 mm; the median is 2-3 mm) and the king / queen crown radius 95th percentile (3 mm). A king's cross is about 3 pixels wide at 1 px per mm and is lost by the colour segmentation in some scenes; the queen's finial likewise. That is exactly the case the wrist rule triggers on (`profile.wrist_needed`: k sigma above 3 mm for the king height or 1 mm for the crown radius). The wrist close-up as built here gives a small gain on the crown radius and none on the height (slide 10); the first batch of views was poor (rolled camera, gripper jaws in the picture), the view planner now inverts the view (distance, elevation, azimuth, upright image) and checks a ray-cast line of sight, and the re-render is queued.
- **Knight**: modelled as a lathe body plus a head box; exported as its ENVELOPE (every slice in the head's height range reaches the head tip), which is conservative. The heading is not trusted (front and back are not separated; `has_head_orientation` is false), so the planner should treat the knight as a cylinder of the envelope radius. Its error is the largest of any piece (max radius {3.4} mm median).
- **Uncertainty**: the fit's own sigma is 0.3-0.5 mm and meaningless next to the real errors, so sigma_total = hypot(fit sigma, floor(dimension, type)) with the floor the RMS error on a random half of the scenes. On the other half, over 20 random splits, 67 % of errors fall inside 1 sigma and 94 % inside 2 sigma, so MIN_CLEAR + 2 sigma is a calibrated 95 % margin. This calibrates the pipeline on THIS bench (sim, these sets, these boards); a real set needs one calibration run.

### Planner decisions from the estimated profile
{dec}
### Real-camera resolution
- The sim cameras are the real rig's (overhead 1280x720, 74.9 deg HFOV, f = 836 px; diagonal f = 869 px): the board centre is 0.93-1.3 px/mm (a 55 mm square is 53 px, a 44 mm square 50 px), a 95 mm king is 62 px tall in the overhead view (0.66 px/mm vertically at 54-56 deg elevation) and 122 px in the diagonal view (1.28 px/mm at 24 deg). So 1 mm is about 1 px: the 1-2 mm radius errors of the bench are 1-2 px edge errors (segmentation edge bias ~0.4 px on top of the AA threshold, the fit's own bias), and the thin cross (3 mm) is 3 px.
- Closed loop (perfect classification, ideal calibration, 10 % boundary-pixel flips) the heights are within 1.6 mm (mostly under 0.8 mm) and the radius profile rms 0.35-2.7 mm from 640 to 1920 px wide, with no trend over resolution, i.e. the fit itself is not resolution-limited above ~960 px; the remaining error is the shape model and the part of the silhouette no camera sees. Doubling the resolution (1920x1080 = 1.5 px/mm) would halve the edge errors but does not remove the thin-cross loss; the wrist camera (640 px, HFOV 74.9 deg) at 15 cm gives ~2.8 px/mm, 3x the diagonal view, for the pieces that need it.
- Sub-pixel accuracy: the chamfer residuals are continuous in the parameters (anti-aliased silhouette, signed-distance field), the fit reaches ~0.3 mm (0.3 px) in the closed loop and ~1 mm (1 px) on rendered images with segmentation, sensor noise and calibration error.

{extra}### Using the profile in the planner (interface contract)
- Use `inflate(profile, k)` ONLY for the collision hulls (every radius and height + k sigma, k = 2.1 gives 95 % held-out coverage on the bench). Take the GRASP height and the jaw opening from the bias-corrected POINT estimate: the planner scales the grasp height by the registered piece height and derives the opening from the radius at the grasp height, so feeding it an inflated profile grips a real 95 mm king about 20 % too high and opens the jaws wider. The decision test below registers the inflated profile for everything (collision AND grasp), which is why its estimate is conservative.
- Frame: the profile's frame is the robot-0 frame (origin = the arm origin, the pan axis 38.8 mm ahead on +y), as `Layout.from_board_model` expects.

### Limits and open items
- The slides are rendered at 1280x720 (the 1080p render job is queued behind other agents' jobs). Slide 09b rests on 2 scenes: no trend is visible up to +-1 deg / 3 mm, nothing more. `profile.wrist_needed` (the rule that decides when a wrist look is needed) is a function only; nothing calls it yet.
- Sim only: no real photo has been measured yet; the segmentation is a per-scene colour classifier (a black set on a black board, or ivory on cream, will be flagged inseparable, not solved); the board corners are the #35 sim shortcut (projected true corners + 0.4 px).
- The bench is 19-22 scenes, the calibration of sigma and the bias table are fitted on it; they should be refitted when a real set is available.
- The knight heading and the wrist planner need more work (above). The planner decisions are a plan-only test (castling rook next to the king, six start grasps) on 4 sets.
- `load_scene_profile` in ik_chess is not built; `profile.to_piece_set` / `inflate` / `apply_bias` / `knight_envelope` / `apply_floors` give the `register_piece_set` arguments (native units, `dz`), see `ik_chess/scripts/metrology_decision.py` for the use.
"""
p=R+"docs/scene_metrology.md"
t=open(p).read()
if "RESULTS_PLACEHOLDER" in t:
    t=t.replace("RESULTS_PLACEHOLDER",body)
else:
    i=t.index("## Results & presentation")
    t=t[:i]+body
open(p,"w").write(t)
print("written", len(t))
