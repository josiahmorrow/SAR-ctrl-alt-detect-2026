# Resume point (updated 27/11/2026 04:15 AEST)

Harness: parN.ps1 over sar-env/2/3; log sar-env\_eval\q_parN.log; chained
batches via after_par.ps1 (waits for q_parN.done). agg.py / beach.py /
falses.py / repfeat.py in _scratch (run the last three from ...\dev\eval\runs).
CAUTION: killing by command-line match also matches your own shell if its
command mentions parN.ps1 - exclude $PID.

Kept stack: exp24 = exp23 + exp24 = ps_kept.py = committed
proposed_solution.py (0bfa437). exp24: small 2.67 (0.17 F), medium 2.83 (0.83 F).
(exp23 = exp08 + exp16 + exp19 + exp20: 2.67 / 2.67.) nav4 is built on exp23;
fold exp24 in with make_exp24.py if nav4 is kept.

PLANNER REPLACEMENT APPROVED by Joe 27/11 04:03 ("Go").
nav4 = ps_kept + make_nav1.py (log-odds map, hard chassis-inflated A*,
free-goal) + make_nav4.py (unknown cost 1.5, route re-validation every
0.5 s for hard routes, Bug2 off, heuristic weight 1.3). Offline test:
test_nav4.py (door, narrow door, unknown preference, goal in body, re-check,
timing <= 0.2 s).

nav4 result: small 1.67, medium 2.33 - not kept (sparse startup map:
69-86 wall cells vs ~1000; robot left the building on an unseen route).
nav4b (envelope mask) not run: small bbox reaches x 12.85, useless.
CORRECTION: "sparse startup map" was wrong (old map paints 3x3 per hit).
nav4c: small 1.40, medium 2.75 - rejected. New planner hurts small (route
choice in furnished rooms), neutral on medium.
Running: jobs12 ablation on ps_kept (exp24), 3 seeds: nav4d (log-odds map
only) and nav4e (binary map + hard planner + re-check, unknown 1.0, WF on),
~07:35-08:55 (make_ablation.py).
traj.py <run_dir> <robotN> [every] [t0] [t1] = condensed per-robot timeline.
Last commit: c992446.

STATUS DOC for Joe (Claude Docs): https://claude.ai/artifact/WKhaM2CV27KNVa2WZ7mHCK
(doc id ed756a07-bf42-4557-bf62-5dbab9e272d0, body node 0e85b8ad-4c75).
Update it at every check: At a glance table, Experiment log (newest first),
Where victims are lost, Current plan, and add a row to "Updates to this doc".

27/11 09:05: planner ablation negative (nav4d 1.67/2.00, nav4e 1.33/1.33 at
3 seeds vs exp24 2.67/3.33). PLANNER LINE CLOSED. Streak since exp24: 4.
Running: jobs13 exp24x = ps_kept seeds 6-11 (S+M), ~09:00-10:20.
Last commit: e1396bf. Status doc updated to rev 21.
Asked Joe: continue local fixes / new nav approach / stop and write up?

27/11 10:30: exp24x (kept stack seeds 6-11) lower: small 2.17, medium 2.50
(4 seeds). 12-seed kept estimate ~2.4 / ~2.7. Scorer uses TRUE robot
position (read only). Queued (chained, jobs14): exp25 = kept + exp18 flank
triggered by denim depth spread p90-p10 >= 0.35 m (make_exp25.py, uses
make_exp18k.py). Compare against exp24 seeds 0-5. Streak 4. Commit f9d492f.
Status doc rev 23.

27/11 12:10: exp25 rejected (small 2.83, medium 2.33). Streak 5. Commit
cbb62b3. Status doc rev 29. Running jobs15: v180 = ps_kept at 180 s on the
UNTOUCHED worlds (parN -MissionS 180), small/medium/large seeds 0-2.

27/11 13:00: v180 (kept @180 s, untouched): small 2.33, medium 2.33, large 0/5.
missed.py: small v1 seen but blocked near-prior-report (9/12 misses);
small v4 rejected denim-area-small (0.026-0.031 m2); medium v1 never seen.
Running jobs16: exp26 = area gate 0.022 within 3 m of unreported estimate
(make_exp26.py), ~12:55-14:15. Commit 8afa202. Status doc rev 31.

27/11 14:25: exp26 seeds 0-5 mixed (small 2.67, medium 2.33). Running
jobs17 exp26x seeds 6-11 (to ~15:40); decide on 12 seeds vs exp24+exp24x
(small 2.42, medium 2.67). Next idea for small v1: detect two distinct
denim bodies in one frame -> licence a second report near a prior one;
first do a snapshot run (SAR_SNAP_DIR, small seed 6) to inspect frames.
Commit a784939. Status doc rev 34. Streak 5 (exp26 pending).

27/11 15:45: exp26 REJECTED on 12 seeds (medium 2.30 vs 2.67). Streak 6.
Commit c3f607f. Status doc rev 41. snaprun.ps1 launched: waits for exp26x
S11/M11, then kept stack small seed 6 with SAR_SNAP_DIR =
sar-env\_eval\snaps\snapS6 (tag snapS6). Inspect robot2's frames after it
reports v2 (~31 s): are v1 and v2 both visible as separate denim blobs?

27/11 16:45: snapS6 done. v1/v2 never two blobs in one frame. Real cause:
REPO_MATCH disclaims the v1 estimate (2.94,-3.12) at the v2 report, then
homing advances the itinerary anyway and HOME_BLOCK_R_M (1.5) blocks v1
(147 frames). Same disclaimer in 5/6 exp24 small runs.
exp27 = make_exp27.py on ps_kept -> ps_exp27.py (disclaimed-estimate
licence, TWO_BODY flag). Running jobs18 (S+M seeds 0-5) from 16:33, ~17:55.
Decide: kept if both worlds up/level (mixed -> extend seeds 6-11 per
protocol). grep logs for "exp27 two-body report" / "exp27 keeping".
Commit f0e5a35. Status doc rev 43. Streak 6.

27/11 18:20: exp27 REJECTED (small 1.40 /5, medium 2.20 /5, S2 void
timeout). Reverted (main env = ps_kept, clean). Commit dacaa46. Doc rev 46.
Streak 7. Over 24 kept runs: end-on near misses (report 1.0-1.2 m) cost 5
victims (small S7 v3, S10 v2; medium M5/M6/M11 v3 at ~(13.2,-20.6), the v3
flyover estimate spot); crate phantom at ~(15.4,-12.6) in 8/12 medium runs.
Camera depth bottoms at 0.62 m so "report closer" is not available.
Put to Joe 18:20: (a) switch to 180 s-focused work, (b) generalisation
check, (c) stop and write up, (d) spend last 3 experiments on end-on
flanking / phantom. No batch running. Next check 21:00.

27/11 20:15: Joe chose (d) at 19:31. End-on near misses: no separating
feature, no experiment. snapM3 (medium s3, crate at 73 s) + texcheck.py:
hp = mean|V-blur5(V)|/meanV on eroded denim blob; crate 0.0047-0.0070 at
report range (0.0094 at 1.1 m), victims >= 0.0103. exp28 = make_exp28.py on
ps_kept (FINE_HP_MIN 0.0085 at report time + flat-spot homing block 1.0 m).
jobs19 running from 20:12 (~21:35). grep "exp28 flat surface". Kept only if
crate phantom gone and no true victim refused / finds not down. Commit
1c4e6cb. Doc rev 47. Streak 7. The 21:00 scheduled check predates this:
just confirm exp28 is running.

27/11 21:50: exp28 REJECTED. Crate refused in all medium runs, but medium
v3 (11.9,-20.4) has hp 0.0044-0.0077 (same as crate) and was refused
(found 0/6). Small 2.83, medium 2.33. Commit 39cae23. Doc rev 49. Streak 8.
No sound hypothesis left for option (d). Mini idle, main env = ps_kept.
Waiting on Joe: (b) generalisation check, (c) write up, or (a) 180 s work.
Large world: recommend accept as blocked under rule 2.

28/11 08:15: JOE DIRECTED: fix large (large_world_fix.wbt = no floor(2), dev supervisor; run_batch default, SAR_LARGE_FIX=0 for untouched), work at 180 s (parN -MissionS 180), no stop rule, target 90% all worlds. jobs20 b180 = ps_kept seeds 0-5 S/M/L at 180 running from 08:12. Then: missed.py/falses.py per world at 180, pick fixes by loss size. Ideas: geofence return via trail (if exits <180 s), large-specific losses, time budget (waypoint timeouts, scan durations) at 180 s.

28/11 08:20: Joe: push every idea; relax zero-false and run generalisation check if they help. Chained after b180: jobs21 r26 = ps_exp26 (smaller denim gate near estimates) at 180 s S/M/L seeds 0-5 via after_par180.ps1 (~09:00-09:50).

28/11 09:10: b180 interim: S 2.40, M 2.20, L(repaired) 2.00/5; loss table in log. Queue: r26 (after_par180, auto after b180) then exp29 = make_exp29.py (reported-body homing block 1.2 m) via chain2.ps1 -After r26 (jobs22). Next ideas: partner fp-zone only when partner is in camera FOV (medium v2 M0: both robots blocked at 0.7 m); large v3/v5 never approached (4 estimates for 5 victims, exploration too slow / robots loop at reported body); medium v1 no candidate at 1.2-2 m. NOTE: in PS loops do not use $s as loop var with $S path (case-insensitive clash).

28/11 10:55: b180 FINAL S 2.50 / M 2.17 (0.5F) / L 1.83 of 5. r26 rejected. exp29 running (till ~11:30), then jobs23 via chain2 -After exp29: exp30 (no back-to-back waypoint retry) and exp31 (partner fp-zone only in FOV), each on ps_kept, ~11:30-13:15. Then combine winners (apply make scripts in sequence on ps_kept) and run combo; generalisation check after a keep.

28/11 13:35: exp29, exp30 REJECTED at 180 s. exp31 running (ends ~14:10), then chain_mac.ps1 runs macL = ps_kept on large-repaired 180 s seeds 0-5 with SAR_PRISTINE_DIR=_eval\pristine_macwp (macOS estimates, err 0.13-0.96 m) = ceiling diagnostic (~14:10-14:40). KEY INSIGHT: main loss is flyover victim estimates (flyover_extraction.py IMU projection w/ duration-fitted constants; no estimate within 3 m for small v4, medium v1+v3, large v3+v5). Next thrust: physically grounded victim localisation from the flyover (ArUco origin marker gives scale; chain frame-to-frame homographies / visual odometry on the ground plane, project denim detections). New module, evaluate offline vs ground truth with eval_harness.py / compare_extraction.py before any sim run.

28/11 15:30: macL = 3.17/5 on large (vs 1.83) -> estimates ARE the lever. exp31 mixed; jobs25 running: b180x + exp31x seeds 6-11 S/M/L at 180 (till ~17:10). dev/tools/flyover_vo.py prototype: 2-D tracking (similarity/--rigid/--floor) fails from parallax (camera ~4 m up, m/px 0.0044 at 1920 wide; walls 2.4 m). --mosaic writes %TEMP%\mosaic_<world>.png with truth crosses. NEXT: essential-matrix VO (intrinsics from FOV; floor = deepest plane fixes scale from height; height from ArUco at takeoff), better victim detector (denim + skin + shape). Evaluate offline on all 3 worlds; target every victim within 1 m.

28/11 16:20: BREAKTHROUGH offline: dev/tools/flyover_dr.py (run with --flat; --mosaic writes %TEMP%\dr_mosaic_<w>.png) = body-frame dead reckoning (v=int acc_x, yaw=int gyro_z), ArUco anchor, marker handedness fix (swap X/Y if det>0). All 13 victims within 1.07 m (small .79 .07 .20 .38; medium .47 1.07 .15 .54; large .25 .59 .27 .91 .57). TODO: (1) victim detector to kill spurious blue objects (small 2, medium 1, large 5): denim + adjacent skin/clothing, shape; (2) height/scale without drift (floor flow vs IMU speed); (3) wire into preflight: replace victim CSV + waypoint meta source in the hybrid (flyover_extraction.detect_victims_with_imu_projection / analyse; keep file formats), regenerate pristine (make_pristine --force), run b180-style batch S/M/L 180 s seeds 0-5 as 'dr1'; (4) wall map later. b180x/exp31x (seeds 6-11) still running until ~17:10.

28/11 17:10: flyover_dr.py (solution module) + make_dr1.py -> ps_dr1.py. Pristine rebuilding with ps_dr1 (-X utf8 REQUIRED, else fx print of a tick char throws and it falls back); chain_dr1.ps1 then runs jobs26 dr1 (S/M/L seeds 0-5, 180 s). q_parN.log gets a '[chain] pristine rebuilt' line with the large CSV. Old cache in _eval\pristine_old. NOTE main-env proposed_solution.py currently = ps_dr1; ps_kept.py unchanged until dr1 is judged. If kept: ps_kept = ps_dr1, commit proposed_solution.py + flyover_dr.py, then re-test exp31 and exp29/exp30 on top, generalisation check, 12 seeds.

28/11 17:25: dr1 = WORSE (S 1.83, M 1.67, L 1.00) though estimates accurate: spurious estimates (beds, cart, forklift) eat robot time (second looks, timeouts). jobs27 running: dr2 (dr1 + SECOND_LOOK False + exp30) then dr3 (dr1 + SECOND_LOOK False), 36 runs till ~19:00. Pristine = new estimates (old in _eval\pristine_old; to go back to b180 conditions set SAR_PRISTINE_DIR to it). Do not edit flyover_dr.py while runs are queued (pristine hash -> rebuild). Ideas next: (1) arrive-and-dismiss fast: if within 2 m of an estimate with clear lidar line of sight and no denim candidate in a 360 scan, drop it at once; (2) estimate inside an obstacle (lidar says occupied) -> scan from the nearest free point, no stall wait; (3) order waypoints so each robot's nearest REAL-looking ones go first? no discriminator; (4) spread: assign by travel cost so one robot isn't given both forklift points; (5) beaching on large (robot2 tilt 10 from 86 s, odometry runaway).

28/11 19:10: dr2/dr3 batch FAILED instantly (PowerShell Set-Content -Encoding utf8 wrote a BOM into ps_dr3.py; make_pristine ast.parse choked). BOMs stripped. LESSON: never write .py with PS Set-Content utf8; use [IO.File]::WriteAllText or python. chain_dr23.ps1 now rebuilds pristine (utf8) then runs jobs27 (dr2 then dr3), ~19:25 to ~21:00.

28/11 21:20: dr2 2.00/1.60/1.33, dr3 2.00/1.75/1.00 (< b180 2.50/2.17/1.83). chain_cln.ps1 runs jobs28 'cln' = ps_dr3 + _eval\pristine_clean (spurious rows hand-removed; DIAGNOSTIC ONLY) after dr3 ends, ~21:20-22:10. Decision after cln: if cln >> b180 -> worth solving spurious (ideas: smear suppression near dropped elevated clusters; robot-side instant dismissal); if not -> controller time use is the limit (slow approach, adjacency block, beaching), report to Joe honestly.

28/11 22:30: cln: small 1.80 (worse than b180 2.50!), large 2.50 (better than 1.83), medium INVALID (controller re-ran preflight in-run and regenerated full CSV; check why outputs_are_fresh fails for medium under SAR_PRISTINE_DIR). Small losses with clean accurate estimates: v4 robot within 1.0 m 100+ s with 0 candidates; v1 blocked near-prior-report. NEXT (dr4 on ps_dr3): estimate-based reporting: (a) each report consumes its nearest estimate; homing/report near a prior report allowed when the candidate projects nearer to a different, unconsumed estimate (replaces HOME_BLOCK_R_M logic when estimates exist); (b) arrival report: within ~0.7 m of an unconsumed estimate and scan shows nothing -> report on position (flag: false reports at bedding/forklift). Test (a) and (a+b) separately at 180 s. Joe checkpoint sent 22:30.

28/11 22:45: make_dr4.py (+ --arrival = dr5) on ps_dr3 -> ps_dr4.py / ps_dr5.py. jobs29 via chain_dr45.ps1 (dr4 then dr5, 36 runs, ~22:35-00:20). grep logs for 'dr4 licensed report', 'dr4 estimate', 'dr5 arrival report'. Baseline b180 2.50/2.17/1.83; dr3 2.00/1.60/1.00. AFTER: flyover wall+obstacle map from flyover_dr poses into routing (Joe's question 22:22), then robot coordination (share map, claim targets, share body position).

28/11 22:55 JOE: foundation first. Tomorrow (29/11): make the flyover extraction produce correct outputs: victims CSV (done bar extras), WALL map and OBSTACLE map at fine grain (current grids are 0.05 m/px, 600x600), from flyover_dr poses; score offline vs truth; then feed the map to the robots' planner so they navigate the layout from the start. Order: (1) flyover_map.py offline wall map + score, (2) obstacle/height layer via parallax, (3) report numbers to Joe, (4) wire into nav grid, (5) then coordination. Controller tweaks (dr4/dr5) are secondary to this.

28/11 23:05 JOE: parallel agents approved; Brave closed (other browsers may be closed); Java and WSL/vmmem NOT to be touched (unsure what they are; vmmem may be Claude's VM). Paging file not approved. Stay at 3 sim slots (commit headroom ~3 GB). Usage meter 22:51: weekly all-models 67%, resets in ~1 day (Monday). THREE background agents launched 23:05, offline only, no git, own files: A = dev/tools/flyover_map.py (wall + obstacle map, outputs _scratch\agentA); C = dev/tools/flyover_dr_v2.py + check_dr_v2.py (drop false victim locations, _scratch\agentC); D = _scratch\make_co1..4.py + ps_co*.py (robot coordination patches on ps_dr3). Main session: commits their files, runs sims (dr4/dr5 now; then co1.. on best stack), keeps 3 slots busy.

28/11 23:20: coordination agent DONE: make_co1..4.py (+ ps_co1..4.py on dr3, ps_co*_dr4.py on dr4, ps_co1234*.py), compile-checked only. co1 = target claims (+ fp-zone deadlock relief; set CO1_FP_RELIEF False if stacking exp31), co2 = share body position in 'victim' msg (0.8 m), co3 = share sightings, co4 = share wall cells (riskiest). Robot-to-robot channel is 73. chain_co.ps1 queues jobs30 (co2 then co1 on dr3 base, S/M/L seeds 0-5, 180 s) after dr5 ends (~00:20 -> ~02:10). grep: 'co1 waypoint', 'partner-claim', 'partner-body', 'co2 report withheld'. Agents A (map) and C (false locations) still running.

28/11 23:35: map agent A DONE: dev/tools/flyover_map.py (sparse feature parallax). Walls correctly placed but low recall; best-shift IoU new(height)/new(shape)/current: small .242/.094/.271, medium .137/.241/.158, large .192/.211/.296 -> NOT good enough to replace graded map. Centring ~1 m off on small/medium. Raised-obstacle layer plausible, unvalidated; suggested use: soft cost prior in _nav_low via sim_logs\flyover_raised.npy. Second agent A2 launched: dense near-nadir orthomosaic approach, dev/tools/flyover_ortho.py, outputs _scratch\agentA2. Agent C (false locations) still running.

28/11 23:55: agent C DONE: dev/tools/flyover_dr_v2.py keeps all 13 victims, ZERO false locations offline (small .44 .07 .20 .38; medium .47 1.07 .15 .54; large .26 .60 .21 .91 .35). Rules: object > 1.0 m2 of connected blue-green = not a person; > 0.6 m2 other blue in crop = fabric; big-object footprint vote; limb thickness < 0.08 m = edge (FRAGILE: cart .072 vs thinnest victim .093). Thresholds tuned on these recordings (flag rule 7). chain_co.ps1 CANCELLED. chain_v2.ps1: after dr5 ends -> flyover_dr.py := v2 (v1 backed up to _scratch\flyover_dr_v1_backup.py, old cache to _eval\pristine_dr_v1), rebuild pristine, run jobs31: v2b (ps_dr3) then v2d4 (ps_dr4), S/M/L seeds 0-5 180 s (~00:35-02:30). q_parN.log gets '[chain] v2 pristine <world>' lines: expect 4/4/5 rows. Then co2/co1 (jobs30) on the best base. Agent A2 (ortho wall map) running.

29/11 00:15: agent A2 DONE: dev/tools/flyover_ortho.py. Best-shift IoU new/current: S .278/.271, M .183/.158, L .118/.296 -> not a replacement for graded map. Orthomosaics clean; prior files _scratch\agentA2\<world>_prior.npz (unseen/floor/wall/raised) usable as SOFT nav cost. Large walls 0.2-0.5 m inward (possible ~2% scale/drift at range: CHECK flyover_dr scale far from origin; medium v2 1.07 m error may be the same cause). No agents running now. Sim queue: dr5 ending, then chain_v2 (flyover_dr v2 + rebuild + v2b, v2d4).

29/11 00:30: dr4 1.67/1.50/1.60, dr5 partial 2.00/1.00/1.00 -> both rejected (dr4 licence fired 3x, all dup of v2 via the bedding 'v1' estimate; dr5 arrival never fired). chain_v2 will swap in flyover_dr v2 after dr5 ends (~00:50), rebuild, run v2b (dr3) + v2d4 (dr4) till ~03:00. Next check 03:05: judge v2b/v2d4 vs b180 (2.50/2.17/1.83); then queue co2/co1 on best base (ps_co*_dr4.py exist), 12-seed confirmation of any winner, soft map prior (agentA2 prior npz) as later experiment.

29/11 03:20: v2b 1.50/1.33/2.33, v2d4 1.60/1.20/2.75 (large > b180 1.83; small/medium < b180). flyover_dr.py in the solution folder is NOW v2 (uncommitted in git as flyover_dr.py; committed as dev/tools/flyover_dr_v2.py). Cause on medium: flat 40 s waypoint cap kills far waypoints (23 m) + STALL_ABANDON False. chain_to1.ps1 runs jobs32 after v2d4: to1 (make_to1.py: distance-scaled cap) then to2 (to1 + STALL_ABANDON True), base ps_dr3 + v2 estimates, till ~05:20. Next: best of to1/to2 + co2/co1; small v1 adjacency (dr4 licence had 1 dup on v2 estimates), soft map prior for trapped robots.

29/11 05:40: to1 1.67/1.00/2.50, to2 1.80/1.20/2.25, v2d4 final 1.50/1.33/2.83. Medium: robots reach 1.3-2.3 m of v1/v3 but camera has no candidate; ARRIVE_VIDEO_M 1.6 stops them short. chain_ar1.ps1 runs jobs33 after to2: ar1 = ps_dr5 with ARRIVE_VIDEO_M 0.6 (arrival report within 0.7 m of unconsumed estimate), then ar1co2; till ~07:35. grep 'dr5 arrival report'. BEST SO FAR: small/medium = exp24 + old estimates (2.50/2.17); large = v2 estimates + dr4 (2.83). Nothing beats b180 on all three. Morning summary sent 05:40.

29/11 07:50: to2 rejected; ar1 2.17/2.00/2.50, ar1co2 2.33/2.00/2.50 (co2 never fired); neither beats b180 on all three, not kept. DEFECT: reposition-before-report beaches robot1 on large (L0/L3/L5) and loses a camera-confirmed victim. jobs34 running: rp1 (ar1 + REPOSITION_MAX_M 0.0), then rp1co1 (make_co1 on rp1), seeds 0-5 S/M/L, 180 s; done about 10:00. Judge vs b180 2.50/2.17/1.83 and ar1.

29/11 09:10: rp1 1.83/2.17/2.33, not kept (0 repositions, medium falses down). tiltwhere.py: beaching on/beside the victim is the dominant loss in the ar1 family (large robot1 5/6 seeds, small robot2 S0/S5); estimate = denim (legs) centroid, ARRIVE 0.6 drives onto the body. NEXT: offline flyover body-footprint prototype (principal axis + length of denim patch per cluster, score vs truth), then keep-out capsule + side stand-off approach. rp1co1 finishing about 10:00.

29/11 10:05: rp1co1 2.00/2.20/2.17 not kept (co1 fired 3x). Offline body-shape prototype done (dev/tools/make_flyover_body.py, check_body.py): marker within 0.39 m of the object's long axis (median 0.09), along-axis -0.80..+1.00 m, sign unknown. NEXT: bd1 on rp1 = flyover_dr returns axis; side file next to CSV (check make_pristine/_promote_side_outputs carry it); controller paints capsule (+/-1.1 m, 0.35 half-width; disc if len/wid < 1.5) as persistent low obstacle and uses a broadside viewing point 0.8 m off the axis as the video waypoint; reports stay camera-confirmed. jobs35 = b180 (ps_kept) seeds 6-11 running from 10:01, done about 11:10; CHECK its logs show the old vendored estimates, not v2.

29/11 10:35: bd1 built (make_bd1.py -> _scratch\flyover_dr_v3.py, ps_bd1.py). chain_bd1.ps1 waiting on jobs35 (b180 seeds 6-11), then installs flyover_dr v3 in the working copy (v2 backup _scratch\flyover_dr_v2_backup.py), rebuilds pristine, runs jobs36 = bd1 seeds 0-5. Judge vs b180 (now 12 seeds) and rp1 1.83/2.17/2.33; check 'bd1 body keep-out painted', tiltwhere.py, and that pristine has victim_shapes.json (q_parN.log [chain] lines).

29/11 11:45: b180 on 12 seeds = 2.00/1.92/1.50 (seeds 0-5 flattered it); judge candidates on 12+ seeds. First bd1 queue aborted (shapes json empty: lifted hook has no global json; fixed with local import; invalid runs in runs\_invalid_bd1). RUNNING: chain_bd1b.ps1 -> jobs37, 144 runs (bd1 0-11, rp1 6-11, ar1 6-11, then 12-17 for bd1, b180, rp1, ar1), done about 21:30. JOE: check in once a day only; start each check by reading claude.ai Usage page from the mini (built-in browser); if weekly all-models >= 93 % skip analysis and say so. No agents before Mon 19:59 reset. Next daily check 30/11 about 11:30: agg.py b180 bd1 rp1 ar1; tiltwhere.py bd1_*; grep 'bd1 body keep-out painted' count = 2 per run.

30/11 11:40: 18-seed results: b180 1.94/1.89/1.44; ar1 2.06/2.11/2.17; rp1 1.71/2.17/2.28; bd1 2.33/TIMEOUT x18/2.00 with 2.1 false/run on large (reports from 1.08 m) but zero long tilts on large. ps_kept unchanged. Usage page not readable (built-in browser not signed in). jobs38 running: b180o/ar1o/rp1o on original large (SAR_LARGE_FIX=0), seeds 0-11, done about 14:00. NEXT daily check 01/12 11:30: agg.py b180o ar1o rp1o; then fix bd1: (1) medium stall (check controller log timing / A* budget with goal inside keep-out; try goal snapped to nearest non-low cell), (2) report only when within about 0.9 m of the object's axis line or after homing closes, so stand-off reports are not made from > 1.0 m.

30/11 20:45 (supersedes the 11:40 NEXT list): usage 1 % after reset; built-in browser on the mini is signed in. Original large: b180o 0.00, ar1o 0.25, rp1o 0.25 of 5. bd1 medium timeouts = in-run flyover re-analysis in env2/3 (wrong recording path in .last_recording), fixed in make_pristine.restore. RUNNING jobs39: bd1 medium 0-11; bd2 (= bd1, ARRIVE_VIDEO_M 0.6) S/M/L 0-11; done about 00:00. Daily check: agg.py b180 ar1 rp1 bd1 bd2 (seeds 0-11 comparison); tiltwhere.py bd2_*; falses for bd2 large victim2 distance. OPEN with Joe: adopt ar1 as working base? (arrival report without sight).

30/11 20:50: JOE: go with (a) repaired large as the reference world and (b) longer mission time, provided the week's work is not wasted (it is not). Report every candidate at 180 s (like-for-like) AND 600 s. chain_x6.ps1 waits for jobs39 then runs jobs40 at 600 s: x6b / x6ar1 / x6rp1 / x6bd2, seeds 0-5, done about 10:30 on 01/12. Daily check: agg.py for both lengths; at 600 s also check robots leaving the building (outside.py) and beaching (tiltwhere.py).

30/11 21:20: bd medium stall = A* budget blown with the goal inside the keep-out, then replanning every tick. bd3 (snap goal, 1 s retry guard, ARRIVE 0.75) and bd4 (ARRIVE 0.6) running as jobs39b (72 runs, 180 s, done about 01:45); chain_x6 then runs jobs40 at 600 s with x6bd3 (done about midday 01/12). Daily check: agg.py b180 ar1 rp1 bd3 bd4 on seeds 0-11; agg.py x6b x6ar1 x6rp1 x6bd3; tiltwhere/falses for bd3.
  
01/12 11:50: 12-seed 180 s: b180 2.00/1.92/1.50, ar1 2.08/2.08/2.25, rp1 2.00/2.25/2.42, bd3 1.25/1.50/2.67, bd4 1.42/1.67/2.50. 600 s 6-seed: x6b 2.67/2.33/2.50, x6ar1 2.50/2.33/3.50, x6rp1 2.50/2.60/3.67, x6bd3 1.83/1.83/3.80. rp1 best all-round; keep-out helps large only. RUNNING chain_bd5.ps1: jobs41 = bd5 (keep-out except the target body, make_bd5.py on ps_bd4) 180 s seeds 0-11, then jobs42 at 600 s = x6bd5 0-5, x6b and x6rp1 6-11; done about 22:00. Summary tool: _scratch\daily.py <seeds> exp... (write output to a file; run from cmd with set "PYTHONUTF8=1"; do NOT run tiltwhere over 600 s logs inline, it is slow). Usage 7 pct on 01/12. OPEN with Joe: adopt rp1 as working base (includes arrival report without sight).  
  
02/12 11:40: bd5 2.08/1.75/2.64 at 180 s (rp1 2.00/2.25/2.42); on seeds 1-11 bd5 2.09/1.73/2.70 vs rp1 2.18/2.27/2.36. 600 s 12 seeds: x6b 2.58/2.25/2.38, x6rp1 2.33/2.55/3.60; x6bd5 (6) 2.50/1.83/3.33. Keep-out line (bd1-5) CLOSED; rp1 still best. RUNNING chain_tg1.ps1: jobs43 = tg1 (6 deg, 0.10 s) and tg2 (8 deg, 0.20 s) near-body tilt guard on rp1, 180 s seeds 0-11; jobs44 = x6tg1, x6tg2 600 s seeds 0-5; done about 20:00. Daily check 03/12: daily.py 12 rp1 tg1 tg2 ; daily.py 6 x6rp1 x6tg1 x6tg2 (long-tilt column is the target). Usage page needs get_page_text max_chars 5000; usage 12 pct on 02/12. OPEN with Joe: adopt rp1 as base.  
  
03/12 11:40: tg1 1.83/1.92/2.75, tg2 2.33/2.00/2.08 at 180 s (rp1 2.00/2.25/2.42): not kept, approach tweaks have plateaued. Loss accounting for rp1 (misscat.py on missed.py output): 76 misses = A never-near 28, B near-blind 17, C in-radius-and-seen 20, D seen-far 11. RUNNING chain_sr1.ps1: sr1 (stuck robot reports a candidate within 1.0 m) jobs45 180 s seeds 0-11, jobs46 600 s seeds 0-11 (x6sr1), done about 18:15. Daily check 04/12: daily.py 12 rp1 sr1 ; daily.py 12 x6rp1 x6sr1 ; count "sr1 stuck report" lines and their verdicts (falses.py). Then A and B are the remaining losses: navigation to large victims 1 and 3 / medium victim2, and perception of small victims 3 and 4. Usage 16 pct on 03/12. OPEN with Joe: adopt rp1 as base.  
  
04/12 11:45: sr1 2.50/2.25/2.00 at 180 s, x6sr1 2.42/2.75/3.62 at 600 s: not kept (noise; C on large got worse). Seven variants since rp1 do not separate from it. navfail.py: the same two flyover targets per world are skipped in most runs at 180 s and 600 s: small (2.1,5.9) (8.9,6.8); medium (9.1,-26.5) (16.8,-15.9); large (15.7,-7.0) (8.8,2.4). NAVIGATION TO THOSE ROOMS IS THE LIMITER. Mini idle. NEXT (05/12): offline diagnosis of why (traj.py / robot path vs true walls from eval_harness, where each robot is when it times out; door widths; what the nav grid believed), then a navigation design proposal to Joe before coding (planner-level change needs his approval). Usage 21 pct on 04/12. OPEN with Joe: adopt rp1 as base.  
  
05/12 11:45: navwhy.py: 93 of 117 abandoned robot-runs end with a true wall between robot and target; robots sit against long walls. Cause: soft-cost-only planner routes THROUGH mapped walls (30 per cell = 7 m detour). RUNNING chain_nw1.ps1: jobs47 = nw1 (HARD_WALL_FIRST True on rp1) and nw2 (nw1 + to1 distance-scaled waypoint budget), 180 s seeds 0-11; jobs48 = x6nw1 600 s seeds 0-11; done about 20:00. Daily check 06/12: daily.py 12 rp1 nw1 nw2 ; daily.py 12 x6rp1 x6nw1 ; navfail.py nw1 12 and navwhy.bat nw1 (are the six targets reached now?). Other findings to act on next: medium estimates sit 0.06-0.21 m from a wall (goal in wall); small target 1 robots stop at 0.7-0.9 m and never satisfy ARRIVE 0.6. Usage 26 pct on 05/12. OPEN with Joe: adopt rp1 as base.  
  
06/12 11:50: nw1 2.08/1.83/2.08, nw2 1.75/1.50/1.91 at 180 s; x6nw1 2.36/2.33/3.73: not kept, same targets still abandoned. RUNNING chain_gs1.ps1: gs1 (planning goal snapped off walls, on rp1) jobs49 180 s + jobs50 600 s, seeds 0-11, done about 19:30. Usage page shows plan PRO now (10 pct of week): keep daily checks lean. Daily check 07/12: d0612.bat pattern with daily.py 12 rp1 gs1 / x6rp1 x6gs1 and navfail.py gs1 12. If nothing moves: stop running variants and write Joe a decision note (rp1 as final base; navigation redesign needs his approval).  
 
06/12 11:50 JOE: "Go for rp1" = rp1 ADOPTED as the working base. ps_kept.py = ps_rp1.py (old exp24 kept as _scratch\ps_kept_exp24.py); proposed_solution.py and flyover_dr.py (v3, return value identical to v2; rp1 does not use the shapes) committed. Joe also: do NOT economise for the Pro plan, he upgrades to Max on Wed 09/12; usage stop threshold back to 93 pct. 
  
07/12 11:40: gs1 1.67/1.67/2.55 at 180 s, x6gs1 large 8/12 timeouts: not kept. Tenth variant on rp1 without gain; NO MORE VARIANTS. Mini idle. rp1 is the committed base (b04fc46). Decision note sent to Joe with 3 navigation redesign options (1 flyover wall prior 150-250 lines; 2 target-directed frontier exploration 200-300 lines, recommended; 3 doorway graph planner 400+). WAIT for Joe's choice before building anything; no daily check scheduled.  
  
09/12 13:45: JOE "GO" (back on Max) = option 2 approved. navstate/trajline: robots dither in 1 m pockets (20-37 m travelled per 80 s), not parked; large (8.8,2.4) is beaching. RUNNING chain_tf1.ps1: jobs51 tf1/tf2 (stall -> committed BFS route through seen-free space to target or best frontier; tf2 restarts the timeout once) 180 s seeds 0-11, then jobs52 x6tf1/x6tf2 600 s; done about 22:45. Check: daily.py 12 rp1 tf1 tf2 ; daily.py 12 x6rp1 x6tf1 x6tf2 ; navfail.py tf1 12 ; counts of "tf1 known route" / "tf1 frontier route"; navstate.py tf1.  
  
09/12 13:45: JOE "GO" (back on Max) = option 2 approved. navstate/trajline: robots dither in 1 m pockets (20-37 m travelled per 80 s), not parked; large (8.8,2.4) is beaching. RUNNING chain_tf1.ps1: jobs51 tf1/tf2 (stall -> committed BFS route through seen-free space to target or best frontier; tf2 restarts the timeout once) 180 s seeds 0-11, then jobs52 x6tf1/x6tf2 600 s; done about 22:45. Check: daily.py 12 rp1 tf1 tf2 ; daily.py 12 x6rp1 x6tf1 x6tf2 ; navfail.py tf1 12 ; counts of "tf1 known route" / "tf1 frontier route"; navstate.py tf1.  
  
09/12 13:45: JOE "GO" (back on Max) = option 2 approved. navstate/trajline: robots dither in 1 m pockets (20-37 m travelled per 80 s), not parked; large (8.8,2.4) is beaching. RUNNING chain_tf1.ps1: jobs51 tf1/tf2 (stall -> committed BFS route through seen-free space to target or best frontier; tf2 restarts the timeout once) 180 s seeds 0-11, then jobs52 x6tf1/x6tf2 600 s; done about 22:45. Check: daily.py 12 rp1 tf1 tf2 ; daily.py 12 x6rp1 x6tf1 x6tf2 ; navfail.py tf1 12 ; counts of "tf1 known route" / "tf1 frontier route"; navstate.py tf1.  
  
09/12 13:45: JOE "GO" (back on Max) = option 2 approved. navstate/trajline: robots dither in 1 m pockets (20-37 m travelled per 80 s), not parked; large (8.8,2.4) is beaching. RUNNING chain_tf1.ps1: jobs51 tf1/tf2 (stall -> committed BFS route through seen-free space to target or best frontier; tf2 restarts the timeout once) 180 s seeds 0-11, then jobs52 x6tf1/x6tf2 600 s; done about 22:45. Check: daily.py 12 rp1 tf1 tf2 ; daily.py 12 x6rp1 x6tf1 x6tf2 ; navfail.py tf1 12 ; counts of "tf1 known route" / "tf1 frontier route"; navstate.py tf1.  
  
09/12 13:45: JOE "GO" (back on Max) = option 2 approved. navstate/trajline: robots dither in 1 m pockets (20-37 m travelled per 80 s), not parked; large (8.8,2.4) is beaching. RUNNING chain_tf1.ps1: jobs51 tf1/tf2 (stall -> committed BFS route through seen-free space to target or best frontier; tf2 restarts the timeout once) 180 s seeds 0-11, then jobs52 x6tf1/x6tf2 600 s; done about 22:45. Check: daily.py 12 rp1 tf1 tf2 ; daily.py 12 x6rp1 x6tf1 x6tf2 ; navfail.py tf1 12 ; counts of "tf1 known route" / "tf1 frontier route"; navstate.py tf1.  
