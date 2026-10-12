# config

*File `config.m` · 200 lines · script*

| ℹ️ **Standard Technique** |
| --- |
| A configuration file; what is novel is documented on the pages of the stages that read each section. |

## What It Does

Every parameter of the pipeline in one function, grouped by the stage that reads it, each with a comment saying what it does and, where it was tested, what happened when it was changed. The tags in the comments carry meaning: FIXED values were validated and should not need tuning, DERIVED values are computed from others, EXPERIMENT values are still under test. Event Studio reads these tags to decide what to show as tunable.

## Line By Line

Every line of the file, in order. The code is quoted from the file itself.

### 1. Signature And Help

*Lines 1–12*

```matlab
function cfg = config()
    %   This function initializes all user defined constants
    %   for the reconstruction pipeline. Only the scenario inputs and the
    %   few parameters that depend on the scene are set here -- every
    %   other constant is filled in by 'derived_parameters', which
    %   documents where each value comes from (see PARAMETERS.md).
    %
    %   INPUTS: NONE
    %
    %   OUTPUTS:
    %       CFG -> Struct, contains user parameters.

```

`cfg = config()` takes nothing and returns the struct.

### 2. Data: The Recording

*Lines 13–20*

```matlab
    % data: sets the import parameters
    %-----%
    cfg.data.hdf5_dir     = '/home/alexandercrain/esfm_work/hdf5/';   % verification recording (ROT-NOM)
    cfg.data.hdf5_file    = 'ROT-NOM.hdf5';
    cfg.data.start_time_s = 60.0;    % T0 [s]: first event time used
    cfg.data.end_time_s   = 185.0;   % T1 [s]: last event time used
    %-----%

```

Folder and file of the HDF5 recording and the time window used, in seconds from the recording's first event.

### 3. Camera: The Calibration File

*Lines 21–24*

```matlab
    % camera: set the camera intrinsics (the image size is read from here too)
    cfg.camera.calibration_xml = ['calibration_camera_DVXplorerM_DXUS0047' ...
        '-2026_07_27_11_26_49-fisheye.xml'];

```

The OpenCV XML next to this file; the image size is read from it too.

### 4. Shared Constants

*Lines 25–31*

```matlab
    MIN_EVENTS  = 3;    % FIXED: events that make a feature (claim, seed, warped support)
    GATE_PX     = 3.0;  % FIXED: how far an event may sit from a predicted edge [px]; 2 ok, 4 worse
    MAX_RMS_PX  = 2.0;  % FIXED: largest normal reprojection RMS a landmark may have [px]; 1.5-3 insensitive
    MIN_OBS     = 20;   % FIXED: samples that make a track trustworthy (warm tracks, final refinement)
    MAX_GAP_S   = 1.5;  % FIXED: time a 2D track may go unseen before it is dropped [s]
    LM_ITERS    = 10;   % FIXED: LM budget of every joint adjustment; x0.5 and x2 insensitive

```

Six numbers several sections use: the events that make a feature, the pixel gate, the largest acceptable landmark RMS, the samples that make a track trustworthy, the longest gap a track may go unseen, and the LM iteration budget of the joint adjustments.

### 5. Output And Scale

*Lines 32–36*

```matlab
    % output: where results go, and the metric scale
    cfg.output.dir                = fullfile(pwd, 'output_current');
    cfg.output.known_width_m      = 1.27;  % panel span used for scaling [m]
    cfg.output.scale_endpoint_ids = [];    % two original landmark IDs spanning the known width, if known

```

The output folder; the known panel span the blind scale is fitted to; optional endpoint ids for an exact scale.

### 6. Slice Length

*Lines 37–39*

```matlab
    % data
    cfg.data.slice_s = 0.1;  % FIXED: batch length [s]; 0.05 insensitive (latency/compute choice)

```

0.1 s slices everywhere (tracker, loop, closure).

### 7. Surface Flow

*Lines 40–55*

```matlab
    % surface: the plane fit is done in a normalized space where one pixel
    % and sigma_s seconds have the same length. Scaling sigma_s with the
    % temporal window keeps the cell's shape in that space constant, so the
    % shape thresholds below do not depend on the scene
    cfg.surface.cell_px             = 8;     % FIXED: spatial cell [px]; 6 and 10 mildly worse
    cfg.surface.stride_px           = 4;     % EXPERIMENT: spacing of overlapping cells [px]; use cell_px for the original grids
    cfg.surface.cell_s              = 0.8;   % temporal window of a surface cell [s]; scale as 1/(image speed)
    cfg.surface.sigma_s             = cfg.surface.cell_s * 0.0375;  % DERIVED: 0.03 s at cell_s = 0.8 s
    cfg.surface.min_events_per_cell = 15;    % FIXED: minimum for a stable 3x3 covariance; 10 mildly worse
    cfg.surface.min_time_normal     = 0.05;  % FIXED: rejects static/flickering edges (planes containing the time axis); REQUIRED
    cfg.surface.max_planarity_ratio = 0.45;  % FIXED: thin-sheet test in normalized space; 0.35 and 0.55 both worse
    cfg.surface.min_warped_support  = MIN_EVENTS;  % FIXED: REQUIRED (removing it degrades the cloud)
    cfg.surface.split_polarities    = true;  % FIXED: structural choice
    cfg.surface.two_offset_grids    = true;  % use a second half-window temporal grid (original diagonal shift when stride_px = cell_px)

    %-----%
```

Cell size and stride (overlap), the temporal window and the time scale derived from it, the minimum events per cell, the time-normal and planarity thresholds, the warped-support minimum, the polarity split and the second temporal grid. See [[surface.compute|surface-compute]] and [[surface.fit_cells|surface-fit_cells]].

### 8. 2-D Tracker

*Lines 56–77*

```matlab
    % track: 2D Kalman tracker, shared by the seed tracks, the
    % initialisation tracks (track.*) and the progressive candidates
    % (prog.cand_*). Settings frozen after the ablation of 2026-10-09.
    cfg.track.gate_px       = GATE_PX;
    cfg.track.disc_px       = GATE_PX;      % events a track may claim: within this disc of the prediction
    cfg.track.seed_cell_px  = 2 * GATE_PX;  % DERIVED: seed cells span one gate diameter (6 px)
    cfg.track.min_events    = MIN_EVENTS;
    cfg.track.max_miss      = round(MAX_GAP_S / cfg.data.slice_s);  % DERIVED: slices in MAX_GAP_S
    cfg.track.min_length    = MIN_OBS;
    cfg.track.cos_edge      = cosd(20);     % FIXED: claimed events move within 20 deg of the track's normal (signed); 35 worse
    cfg.track.min_coherence = 0.7;          % FIXED: a seed cell needs one flow direction (mean resultant length)
    cfg.track.sigma_n       = 1.0;          % FIXED: centroid measurement noise [px]
    cfg.track.sigma_v_floor = 1.0;          % FIXED: normal-flow velocity measurement noise, floor [px/s]
    cfg.track.sigma_v_rel   = 0.3;          % FIXED: ... relative part
    cfg.track.q_acc         = 40;           % FIXED: process noise, image acceleration [px/s^2]
    cfg.track.seed_sigma_t  = 3.0;          % FIXED: along-edge position uncertainty of a seed [px]
    cfg.track.seed_sigma_v  = 3.0;          % FIXED: velocity uncertainty of a seed [px/s]
    cfg.track.dormant_s     = 3.0;          % FIXED: a lost track can be resumed for this long [s]
    cfg.track.dormant_gate_px = 8;          % FIXED: position gate for resuming a lost track [px]
    cfg.track.dormant_cos   = cosd(25);     % FIXED: normal agreement for resuming a lost track
    %-----%

```

The claim disc and seed cell, the minimum events and length, the allowed misses, the direction gate, the seed coherence, the measurement and process noises, the seed covariances and the dormant/resume settings. See [[track.track_events|track-track_events]].

### 9. Adjuster

*Lines 78–95*

```matlab
    % adjust: robust bundle adjustment. Image residuals are in pixels, so
    % the prior weights below are "pixels of equivalent error per unit"
    cfg.adjust.tangent_weight     = 0.15;  % FIXED: along-edge/across-edge noise ratio; 0.10 and 0.25 mildly worse
    cfg.adjust.cauchy_px          = 4.0;   % FIXED: robust scale [px], also used by the warm fits; 2 insensitive
    cfg.adjust.min_depth          = 0.2;   % FIXED: depth limit [model units, range at t0 = 1]; never active here
    cfg.adjust.depth_weight       = 50;    % FIXED: hinge weight [px/unit]; x10 and /10 bit-identical (never active)
    cfg.adjust.lambda_rotation    = 250;   % FIXED: angular curvature weight [px per deg/s^2]; x3 and /3 insensitive
    cfg.adjust.lambda_translation = 1;   % Translation curvature [px per permille/s^2], validated with moving rendered events
    cfg.adjust.velocity_weight    = 3000;   % Total translation velocity [px/(range/s)]
    cfg.adjust.pull_fraction      = 0.1;   % FIXED: pull toward zero correction, relative to the curvature weights; /10 and x3 insensitive
    cfg.adjust.gauge_weight       = 5e3;   % FIXED: gauge (t0) constraint, just "large"; /10 lets the scale gauge drift
    cfg.adjust.centroid_weight    = 50;    % FIXED: gauge (centroid along axis), just "large"
    cfg.adjust.damping0           = 1e-3;  % FIXED: standard Levenberg-Marquardt constants
    cfg.adjust.damping_down       = 3;
    cfg.adjust.damping_up         = 4;
    cfg.adjust.max_attempts       = 6;
    cfg.adjust.step_tol           = 1e-8;
    %-----%
```

The tangent weight, the Cauchy scale, the depth limit and hinge weight, the curvature and velocity priors, the pull and gauge weights, and the LM damping constants. See [[adjust.refine|adjust-refine]] and [[adjust.prior_residuals|adjust-prior_residuals]].

### 10. Convergence And Solver

*Lines 96–107*

```matlab
    % Convergence and solver (2026-10-11). The LM budgets are ceilings: a
    % call stops once the robust cost has decreased by less than cost_tol
    % (relative) on cost_tol_streak consecutive accepted steps. 'schur'
    % eliminates the landmarks in 3x3 blocks and solves the dense motion
    % system (no sparse matrices, same step to rounding); 'sparse' is the
    % original full sparse normal-equations solve, kept for A/B checks.
    cfg.adjust.cost_tol        = 1e-6;
    cfg.adjust.cost_tol_streak = 2;
    cfg.adjust.solver          = 'schur';
    %-----%

    %-----%
```

The relative cost tolerance, how many consecutive small decreases mean convergence, and which solver (`schur` or `sparse`).

### 11. Seed Tracks

*Lines 108–116*

```matlab
    % warm: the seed tracks that every re-association pass starts from,
    % and the adjuster settings those passes share
    cfg.warm.cauchy_px              = cfg.adjust.cauchy_px;
    cfg.warm.min_depth              = cfg.adjust.min_depth;
    cfg.warm.tangent_weight         = cfg.adjust.tangent_weight;
    cfg.warm.free_mean_velocity     = true;   % Fit baseline V in global/final solves; spline models departures from it
    cfg.warm.adjust_iterations      = LM_ITERS;
    cfg.warm.duration_s             = 6.0;    % seed-track window [s]; the first slices of every re-association pass

```

Settings shared with the adjuster, whether the drift is free, the iteration budget and the 6 s seed window.

### 12. Knot Spacing

*Lines 117–118*

```matlab
    cfg.traj.knot_spacing_s  = 1.0;           % spline knot spacing [s]; shortest time scale of spin-rate changes

```

The spline's knot spacing: the shortest time scale of rate changes the model can follow.

### 13. Initialisation

*Lines 119–134*

```matlab
    % init: the motion from 2D tracks over a long window (warm.init_tracks),
    % then re-association rounds over that window (prog.reassociate)
    cfg.init.window_s          = 48.0;        % initialisation window [s]; must cover >= 190 deg of rotation (6 s is ill-posed)
    cfg.init.chunk_s           = 10.0;        % tracks run in chunks of this length so none slides far along its edge
    cfg.init.min_track_length  = 8;           % samples a track needs to count
    cfg.init.rate_seeds_deg_s  = [2 4 6];     % starting rates, both signs are tried; selection by cost
    cfg.init.axis_guess        = [0 -1 0];    % starting axis (vertical in the camera frame); the adjuster frees it
    cfg.init.iterations        = 50;          % LM budget of each start
    cfg.init.reject_rounds     = 6;           % blind rejection rounds; converges in ~4
    cfg.init.reject_track_rms  = 0.8;         % a track is kept while its normal RMS is below this [px]
    cfg.init.reject_obs_px     = 1.5;         % an observation is kept while its residual is below this [px]
    cfg.init.reject_iterations = 30;          % LM budget of each rejection round
    cfg.init.rounds            = 2;           % re-association rounds over the window
    cfg.init.min_obs           = 8;           % observations a landmark needs to enter a global adjustment
    cfg.init.adjust_iterations = 40;          % LM budget of the global adjustment of a re-association pass
    %-----%
```

The 48 s window, the 10 s chunks, the minimum track length, the rate seeds, the axis guess, the iteration budgets, the rejection rounds and their thresholds, the re-association rounds and their minimum observations. See [[warm.init_tracks|warm-init_tracks]].

### 14. Pruning And Thinning

*Lines 135–149*

```matlab
    % Multi-start pruning and thinning (2026-10-11). Every start first runs
    % prune_iterations on every prune_subsample-th observation of each
    % track; the prune_keep cheapest continue on the full set. thin_every
    % keeps every n-th observation of each track for the whole
    % initialisation (1 = all; 2 halves the stage but moves the init rate
    % by -0.3 %, which changed the closure's alias on ROT-NOM, so it is
    % off). The rejection rounds stop once a round drops less than
    % reject_stop_frac of the rows.
    cfg.init.prune_iterations  = 8;
    cfg.init.prune_subsample   = 4;
    cfg.init.prune_keep        = 2;
    cfg.init.thin_every        = 1;
    cfg.init.reject_stop_frac  = 1e-3;
    %-----%

```

The pruning subsample and iterations, how many starts survive, the optional thinning (off), and the early stop of the rejection rounds.

### 15. Closure

*Lines 150–162*

```matlab
    % closure: the offline rate-scale vote over the whole recording
    % (prog.closure_vote)
    cfg.closure.every_s         = 2.0;            % attempt spacing [s]
    cfg.closure.t_hidden_s      = 15.0;           % a landmark unseen this long is hidden
    cfg.closure.min_obs         = 5;              % observations a landmark needs to vote
    cfg.closure.min_hidden      = 6;              % hidden landmarks needed for an attempt
    cfg.closure.scales          = 0.90 : 0.0025 : 1.10;   % candidate rate scales
    cfg.closure.gate_normal_px  = 4.0;            % claim gates, looser than the loop's (the prediction carries the phase error)
    cfg.closure.gate_tangent_px = 10.0;
    cfg.closure.shifts_px       = [0 0; -6 0; 6 0; 0 -6; 0 6];   % image shifts that absorb a small translation error
    cfg.closure.max_passes      = 2;              % re-association passes after the vote
    cfg.closure.verify_tol      = 0.0025;         % verification vote within this of 1 ends the passes

```

Attempt spacing, the hidden time, the minimum observations and hidden landmarks, the candidate scales, the looser claim gates, the image shifts, the maximum passes and the verification tolerance. See [[prog.closure_vote|prog-closure_vote]].

### 16. Surface Filter

*Lines 163–168*

```matlab
    % filter: landmarks off the local surface (prog.plane_filter)
    cfg.filter.radius_m        = 0.15;        % neighbourhood radius [m]
    cfg.filter.min_neighbours  = 8;           % neighbours needed to decide
    cfg.filter.tolerance_m     = 0.03;        % distance to the local plane that flags a landmark [m]
    %-----%

```

Neighbourhood radius, minimum neighbours and the plane tolerance in metres. See [[prog.plane_filter|prog-plane_filter]].

### 17. Progressive Loop

*Lines 169–186*

```matlab
    % prog: progressive map building
    cfg.prog.local_every_s          = cfg.traj.knot_spacing_s;      % DERIVED: one local adjustment per new knot
    cfg.prog.local_window_s         = 3 * cfg.traj.knot_spacing_s;  % DERIVED: the knots a cubic B-spline segment touches
    cfg.prog.global_growth          = 1.25;   % FIXED: global adjustment when the observations grow by 25 %; 1.10 insensitive
    cfg.prog.flow_half_step_s       = cfg.data.slice_s / 2;         % DERIVED: finite difference over one slice
    cfg.prog.gate_normal_px         = GATE_PX;
    cfg.prog.gate_tangent_px        = cfg.surface.cell_px;          % DERIVED: an edge fragment is one surface cell long
    cfg.prog.image_margin_px        = cfg.prog.gate_tangent_px;     % DERIVED: an off-image prediction can still reach events one gate away
    cfg.prog.min_normal_cos         = 0.5;    % FIXED: edge orientation within 60 deg
    cfg.prog.min_claim_events       = MIN_EVENTS;
    cfg.prog.correction_iterations  = 3;      % FIXED: in-slice motion correction budget (runs every slice)
    cfg.prog.local_iterations       = LM_ITERS;
    cfg.prog.global_iterations      = LM_ITERS;
    cfg.prog.cand_gate_px           = cfg.track.gate_px;
    cfg.prog.cand_max_gap_s         = MAX_GAP_S;
    cfg.prog.cand_min_events        = cfg.track.min_events;
    cfg.prog.seed_cell_px           = cfg.track.seed_cell_px;
    %-----%
```

The local-adjustment cadence and window, the global-growth factor, the flow half step, the claim gates and orientation threshold, the correction budget, the local and global budgets, and the candidate gate, gap, minimum events and seed cell.

### 18. Removed Gains

*Lines 187–189*

```matlab
    % (the alpha-beta gains cand_pos_gain / cand_vel_gain were removed with
    % the alpha-beta candidate filter)
    %-----%
```

A note that the alpha-beta candidate gains no longer exist.

### 19. Candidate Promotion

*Lines 190–194*

```matlab
    cfg.prog.cand_min_samples       = 12;     % FIXED: samples before triangulating; 8 insensitive, 20 loses coverage
    cfg.prog.cand_min_turn_deg      = 8.0;    % FIXED: viewing baseline [deg]; 5 and 12 insensitive
    cfg.prog.cand_min_depth         = cfg.adjust.min_depth;
    cfg.prog.cand_max_rms_px        = MAX_RMS_PX;

```

Samples and turn needed before triangulation, the depth limit and the RMS limit for promotion. See [[prog.promote_candidates|prog-promote_candidates]].

### 20. Final Refinement

*Lines 195–200*

```matlab
    % final: offline refinement after the loop
    cfg.final.min_obs          = MIN_OBS;
    cfg.final.iterations       = [LM_ITERS LM_ITERS];
    cfg.final.max_point_rms_px = MAX_RMS_PX;
    cfg.final.revisit_fraction = 0.8;  % FIXED: diagnostic only ("revisited" flag)
end
```

Minimum observations, the two iteration budgets, the RMS limit and the revisit fraction. See [[prog.final_refinement|prog-final_refinement]].

## Parameters It Reads

From [[config|config]], with the value there and its description:

| parameter | default | meaning |
| --- | --- | --- |
| `cfg.adjust.cauchy_px` | `4.0` | FIXED: robust scale [px], also used by the warm fits; 2 insensitive |
| `cfg.adjust.centroid_weight` | `50` | FIXED: gauge (centroid along axis), just "large" |
| `cfg.adjust.cost_tol` | `1e-6` | – |
| `cfg.adjust.cost_tol_streak` | `2` | – |
| `cfg.adjust.damping0` | `1e-3` | FIXED: standard Levenberg-Marquardt constants |
| `cfg.adjust.damping_down` | `3` | – |
| `cfg.adjust.damping_up` | `4` | – |
| `cfg.adjust.depth_weight` | `50` | FIXED: hinge weight [px/unit]; x10 and /10 bit-identical (never active) |
| `cfg.adjust.gauge_weight` | `5e3` | FIXED: gauge (t0) constraint, just "large"; /10 lets the scale gauge drift |
| `cfg.adjust.lambda_rotation` | `250` | FIXED: angular curvature weight [px per deg/s^2]; x3 and /3 insensitive |
| `cfg.adjust.lambda_translation` | `1` | Translation curvature [px per permille/s^2], validated with moving rendered events |
| `cfg.adjust.max_attempts` | `6` | – |
| `cfg.adjust.min_depth` | `0.2` | FIXED: depth limit [model units, range at t0 = 1]; never active here |
| `cfg.adjust.pull_fraction` | `0.1` | FIXED: pull toward zero correction, relative to the curvature weights; /10 and x3 insensitive |
| `cfg.adjust.solver` | `'schur'` | – |
| `cfg.adjust.step_tol` | `1e-8` | – |
| `cfg.adjust.tangent_weight` | `0.15` | FIXED: along-edge/across-edge noise ratio; 0.10 and 0.25 mildly worse |
| `cfg.adjust.velocity_weight` | `3000` | Total translation velocity [px/(range/s)] |
| `cfg.camera.calibration_xml` | | (not a config.m value) |
| `cfg.closure.every_s` | `2.0` | attempt spacing [s] |
| `cfg.closure.gate_normal_px` | `4.0` | claim gates, looser than the loop's (the prediction carries the phase error) |
| `cfg.closure.gate_tangent_px` | `10.0` | – |
| `cfg.closure.max_passes` | `2` | re-association passes after the vote |
| `cfg.closure.min_hidden` | `6` | hidden landmarks needed for an attempt |
| `cfg.closure.min_obs` | `5` | observations a landmark needs to vote |
| `cfg.closure.scales` | `0.90 : 0.0025 : 1.10` | candidate rate scales |
| `cfg.closure.shifts_px` | `[0 0; -6 0; 6 0; 0 -6; 0 6]` | image shifts that absorb a small translation error |
| `cfg.closure.t_hidden_s` | `15.0` | a landmark unseen this long is hidden |
| `cfg.closure.verify_tol` | `0.0025` | verification vote within this of 1 ends the passes |
| `cfg.data.end_time_s` | `185.0` | T1 [s]: last event time used |
| `cfg.data.hdf5_dir` | `'/home/alexandercrain/esfm_work/hdf5/'` | verification recording (ROT-NOM) |
| `cfg.data.hdf5_file` | `'ROT-NOM.hdf5'` | – |
| `cfg.data.slice_s` | `0.1` | FIXED: batch length [s]; 0.05 insensitive (latency/compute choice) |
| `cfg.data.start_time_s` | `60.0` | T0 [s]: first event time used |
| `cfg.filter.min_neighbours` | `8` | neighbours needed to decide |
| `cfg.filter.radius_m` | `0.15` | neighbourhood radius [m] |
| `cfg.filter.tolerance_m` | `0.03` | distance to the local plane that flags a landmark [m] |
| `cfg.final.iterations` | `[LM_ITERS LM_ITERS]` | – |
| `cfg.final.max_point_rms_px` | `MAX_RMS_PX` | – |
| `cfg.final.min_obs` | `MIN_OBS` | – |
| `cfg.final.revisit_fraction` | `0.8` | FIXED: diagnostic only ("revisited" flag) |
| `cfg.init.adjust_iterations` | `40` | LM budget of the global adjustment of a re-association pass |
| `cfg.init.axis_guess` | `[0 -1 0]` | starting axis (vertical in the camera frame); the adjuster frees it |
| `cfg.init.chunk_s` | `10.0` | tracks run in chunks of this length so none slides far along its edge |
| `cfg.init.iterations` | `50` | LM budget of each start |
| `cfg.init.min_obs` | `8` | observations a landmark needs to enter a global adjustment |
| `cfg.init.min_track_length` | `8` | samples a track needs to count |
| `cfg.init.prune_iterations` | `8` | – |
| `cfg.init.prune_keep` | `2` | – |
| `cfg.init.prune_subsample` | `4` | – |
| `cfg.init.rate_seeds_deg_s` | `[2 4 6]` | starting rates, both signs are tried; selection by cost |
| `cfg.init.reject_iterations` | `30` | LM budget of each rejection round |
| `cfg.init.reject_obs_px` | `1.5` | an observation is kept while its residual is below this [px] |
| `cfg.init.reject_rounds` | `6` | blind rejection rounds; converges in ~4 |
| `cfg.init.reject_stop_frac` | `1e-3` | – |
| `cfg.init.reject_track_rms` | `0.8` | a track is kept while its normal RMS is below this [px] |
| `cfg.init.rounds` | `2` | re-association rounds over the window |
| `cfg.init.thin_every` | `1` | – |
| `cfg.init.window_s` | `48.0` | initialisation window [s]; must cover >= 190 deg of rotation (6 s is ill-posed) |
| `cfg.output.dir` | `fullfile(pwd, 'output_current')` | – |
| `cfg.output.known_width_m` | `1.27` | panel span used for scaling [m] |
| `cfg.output.scale_endpoint_ids` | `[]` | two original landmark IDs spanning the known width, if known |
| `cfg.prog.cand_gate_px` | `cfg.track.gate_px` | – |
| `cfg.prog.cand_max_gap_s` | `MAX_GAP_S` | – |
| `cfg.prog.cand_max_rms_px` | `MAX_RMS_PX` | – |
| `cfg.prog.cand_min_depth` | `cfg.adjust.min_depth` | – |
| `cfg.prog.cand_min_events` | `cfg.track.min_events` | – |
| `cfg.prog.cand_min_samples` | `12` | FIXED: samples before triangulating; 8 insensitive, 20 loses coverage |
| `cfg.prog.cand_min_turn_deg` | `8.0` | FIXED: viewing baseline [deg]; 5 and 12 insensitive |
| `cfg.prog.correction_iterations` | `3` | FIXED: in-slice motion correction budget (runs every slice) |
| `cfg.prog.flow_half_step_s` | `cfg.data.slice_s / 2` | DERIVED: finite difference over one slice |
| `cfg.prog.gate_normal_px` | `GATE_PX` | – |
| `cfg.prog.gate_tangent_px` | `cfg.surface.cell_px` | DERIVED: an edge fragment is one surface cell long |
| `cfg.prog.global_growth` | `1.25` | FIXED: global adjustment when the observations grow by 25 %; 1.10 insensitive |
| `cfg.prog.global_iterations` | `LM_ITERS` | – |
| `cfg.prog.image_margin_px` | `cfg.prog.gate_tangent_px` | DERIVED: an off-image prediction can still reach events one gate away |
| `cfg.prog.local_every_s` | `cfg.traj.knot_spacing_s` | DERIVED: one local adjustment per new knot |
| `cfg.prog.local_iterations` | `LM_ITERS` | – |
| `cfg.prog.local_window_s` | `3 * cfg.traj.knot_spacing_s` | DERIVED: the knots a cubic B-spline segment touches |
| `cfg.prog.min_claim_events` | `MIN_EVENTS` | – |
| `cfg.prog.min_normal_cos` | `0.5` | FIXED: edge orientation within 60 deg |
| `cfg.prog.seed_cell_px` | `cfg.track.seed_cell_px` | – |
| `cfg.surface.cell_px` | `8` | FIXED: spatial cell [px]; 6 and 10 mildly worse |
| `cfg.surface.cell_s` | `0.8` | temporal window of a surface cell [s]; scale as 1/(image speed) |
| `cfg.surface.max_planarity_ratio` | `0.45` | FIXED: thin-sheet test in normalized space; 0.35 and 0.55 both worse |
| `cfg.surface.min_events_per_cell` | `15` | FIXED: minimum for a stable 3x3 covariance; 10 mildly worse |
| `cfg.surface.min_time_normal` | `0.05` | FIXED: rejects static/flickering edges (planes containing the time axis); REQUIRED |
| `cfg.surface.min_warped_support` | `MIN_EVENTS` | FIXED: REQUIRED (removing it degrades the cloud) |
| `cfg.surface.sigma_s` | `cfg.surface.cell_s * 0.0375` | DERIVED: 0.03 s at cell_s = 0.8 s |
| `cfg.surface.split_polarities` | `true` | FIXED: structural choice |
| `cfg.surface.stride_px` | `4` | EXPERIMENT: spacing of overlapping cells [px]; use cell_px for the original grids |
| `cfg.surface.two_offset_grids` | `true` | use a second half-window temporal grid (original diagonal shift when stride_px = cell_px) |
| `cfg.track.cos_edge` | `cosd(20)` | FIXED: claimed events move within 20 deg of the track's normal (signed); 35 worse |
| `cfg.track.disc_px` | `GATE_PX` | events a track may claim: within this disc of the prediction |
| `cfg.track.dormant_cos` | `cosd(25)` | FIXED: normal agreement for resuming a lost track |
| `cfg.track.dormant_gate_px` | `8` | FIXED: position gate for resuming a lost track [px] |
| `cfg.track.dormant_s` | `3.0` | FIXED: a lost track can be resumed for this long [s] |
| `cfg.track.gate_px` | `GATE_PX` | – |
| `cfg.track.max_miss` | `round(MAX_GAP_S / cfg.data.slice_s)` | DERIVED: slices in MAX_GAP_S |
| `cfg.track.min_coherence` | `0.7` | FIXED: a seed cell needs one flow direction (mean resultant length) |
| `cfg.track.min_events` | `MIN_EVENTS` | – |
| `cfg.track.min_length` | `MIN_OBS` | – |
| `cfg.track.q_acc` | `40` | FIXED: process noise, image acceleration [px/s^2] |
| `cfg.track.seed_cell_px` | `2 * GATE_PX` | DERIVED: seed cells span one gate diameter (6 px) |
| `cfg.track.seed_sigma_t` | `3.0` | FIXED: along-edge position uncertainty of a seed [px] |
| `cfg.track.seed_sigma_v` | `3.0` | FIXED: velocity uncertainty of a seed [px/s] |
| `cfg.track.sigma_n` | `1.0` | FIXED: centroid measurement noise [px] |
| `cfg.track.sigma_v_floor` | `1.0` | FIXED: normal-flow velocity measurement noise, floor [px/s] |
| `cfg.track.sigma_v_rel` | `0.3` | FIXED: ... relative part |
| `cfg.traj.knot_spacing_s` | `1.0` | spline knot spacing [s]; shortest time scale of spin-rate changes |
| `cfg.warm.adjust_iterations` | `LM_ITERS` | – |
| `cfg.warm.cauchy_px` | `cfg.adjust.cauchy_px` | – |
| `cfg.warm.duration_s` | `6.0` | seed-track window [s]; the first slices of every re-association pass |
| `cfg.warm.free_mean_velocity` | `true` | Fit baseline V in global/final solves; spline models departures from it |
| `cfg.warm.min_depth` | `cfg.adjust.min_depth` | – |
| `cfg.warm.tangent_weight` | `cfg.adjust.tangent_weight` | – |

## Every Parameter

All `cfg` values as config.m sets them (generated from the file; FIXED, DERIVED and EXPERIMENT tags are the file's own).

| parameter | value | meaning |
| --- | --- | --- |
| `cfg.data.hdf5_dir` | `'/home/alexandercrain/esfm_work/hdf5/'` | verification recording (ROT-NOM) |
| `cfg.data.hdf5_file` | `'ROT-NOM.hdf5'` | – |
| `cfg.data.start_time_s` | `60.0` | T0 [s]: first event time used |
| `cfg.data.end_time_s` | `185.0` | T1 [s]: last event time used |
| `cfg.output.dir` | `fullfile(pwd, 'output_current')` | – |
| `cfg.output.known_width_m` | `1.27` | panel span used for scaling [m] |
| `cfg.output.scale_endpoint_ids` | `[]` | two original landmark IDs spanning the known width, if known |
| `cfg.data.slice_s` | `0.1` | FIXED: batch length [s]; 0.05 insensitive (latency/compute choice) |
| `cfg.surface.cell_px` | `8` | FIXED: spatial cell [px]; 6 and 10 mildly worse |
| `cfg.surface.stride_px` | `4` | EXPERIMENT: spacing of overlapping cells [px]; use cell_px for the original grids |
| `cfg.surface.cell_s` | `0.8` | temporal window of a surface cell [s]; scale as 1/(image speed) |
| `cfg.surface.sigma_s` | `cfg.surface.cell_s * 0.0375` | DERIVED: 0.03 s at cell_s = 0.8 s |
| `cfg.surface.min_events_per_cell` | `15` | FIXED: minimum for a stable 3x3 covariance; 10 mildly worse |
| `cfg.surface.min_time_normal` | `0.05` | FIXED: rejects static/flickering edges (planes containing the time axis); REQUIRED |
| `cfg.surface.max_planarity_ratio` | `0.45` | FIXED: thin-sheet test in normalized space; 0.35 and 0.55 both worse |
| `cfg.surface.min_warped_support` | `MIN_EVENTS` | FIXED: REQUIRED (removing it degrades the cloud) |
| `cfg.surface.split_polarities` | `true` | FIXED: structural choice |
| `cfg.surface.two_offset_grids` | `true` | use a second half-window temporal grid (original diagonal shift when stride_px = cell_px) |
| `cfg.track.gate_px` | `GATE_PX` | – |
| `cfg.track.disc_px` | `GATE_PX` | events a track may claim: within this disc of the prediction |
| `cfg.track.seed_cell_px` | `2 * GATE_PX` | DERIVED: seed cells span one gate diameter (6 px) |
| `cfg.track.min_events` | `MIN_EVENTS` | – |
| `cfg.track.max_miss` | `round(MAX_GAP_S / cfg.data.slice_s)` | DERIVED: slices in MAX_GAP_S |
| `cfg.track.min_length` | `MIN_OBS` | – |
| `cfg.track.cos_edge` | `cosd(20)` | FIXED: claimed events move within 20 deg of the track's normal (signed); 35 worse |
| `cfg.track.min_coherence` | `0.7` | FIXED: a seed cell needs one flow direction (mean resultant length) |
| `cfg.track.sigma_n` | `1.0` | FIXED: centroid measurement noise [px] |
| `cfg.track.sigma_v_floor` | `1.0` | FIXED: normal-flow velocity measurement noise, floor [px/s] |
| `cfg.track.sigma_v_rel` | `0.3` | FIXED: ... relative part |
| `cfg.track.q_acc` | `40` | FIXED: process noise, image acceleration [px/s^2] |
| `cfg.track.seed_sigma_t` | `3.0` | FIXED: along-edge position uncertainty of a seed [px] |
| `cfg.track.seed_sigma_v` | `3.0` | FIXED: velocity uncertainty of a seed [px/s] |
| `cfg.track.dormant_s` | `3.0` | FIXED: a lost track can be resumed for this long [s] |
| `cfg.track.dormant_gate_px` | `8` | FIXED: position gate for resuming a lost track [px] |
| `cfg.track.dormant_cos` | `cosd(25)` | FIXED: normal agreement for resuming a lost track |
| `cfg.adjust.tangent_weight` | `0.15` | FIXED: along-edge/across-edge noise ratio; 0.10 and 0.25 mildly worse |
| `cfg.adjust.cauchy_px` | `4.0` | FIXED: robust scale [px], also used by the warm fits; 2 insensitive |
| `cfg.adjust.min_depth` | `0.2` | FIXED: depth limit [model units, range at t0 = 1]; never active here |
| `cfg.adjust.depth_weight` | `50` | FIXED: hinge weight [px/unit]; x10 and /10 bit-identical (never active) |
| `cfg.adjust.lambda_rotation` | `250` | FIXED: angular curvature weight [px per deg/s^2]; x3 and /3 insensitive |
| `cfg.adjust.lambda_translation` | `1` | Translation curvature [px per permille/s^2], validated with moving rendered events |
| `cfg.adjust.velocity_weight` | `3000` | Total translation velocity [px/(range/s)] |
| `cfg.adjust.pull_fraction` | `0.1` | FIXED: pull toward zero correction, relative to the curvature weights; /10 and x3 insensitive |
| `cfg.adjust.gauge_weight` | `5e3` | FIXED: gauge (t0) constraint, just "large"; /10 lets the scale gauge drift |
| `cfg.adjust.centroid_weight` | `50` | FIXED: gauge (centroid along axis), just "large" |
| `cfg.adjust.damping0` | `1e-3` | FIXED: standard Levenberg-Marquardt constants |
| `cfg.adjust.damping_down` | `3` | – |
| `cfg.adjust.damping_up` | `4` | – |
| `cfg.adjust.max_attempts` | `6` | – |
| `cfg.adjust.step_tol` | `1e-8` | – |
| `cfg.adjust.cost_tol` | `1e-6` | – |
| `cfg.adjust.cost_tol_streak` | `2` | – |
| `cfg.adjust.solver` | `'schur'` | – |
| `cfg.warm.cauchy_px` | `cfg.adjust.cauchy_px` | – |
| `cfg.warm.min_depth` | `cfg.adjust.min_depth` | – |
| `cfg.warm.tangent_weight` | `cfg.adjust.tangent_weight` | – |
| `cfg.warm.free_mean_velocity` | `true` | Fit baseline V in global/final solves; spline models departures from it |
| `cfg.warm.adjust_iterations` | `LM_ITERS` | – |
| `cfg.warm.duration_s` | `6.0` | seed-track window [s]; the first slices of every re-association pass |
| `cfg.traj.knot_spacing_s` | `1.0` | spline knot spacing [s]; shortest time scale of spin-rate changes |
| `cfg.init.window_s` | `48.0` | initialisation window [s]; must cover >= 190 deg of rotation (6 s is ill-posed) |
| `cfg.init.chunk_s` | `10.0` | tracks run in chunks of this length so none slides far along its edge |
| `cfg.init.min_track_length` | `8` | samples a track needs to count |
| `cfg.init.rate_seeds_deg_s` | `[2 4 6]` | starting rates, both signs are tried; selection by cost |
| `cfg.init.axis_guess` | `[0 -1 0]` | starting axis (vertical in the camera frame); the adjuster frees it |
| `cfg.init.iterations` | `50` | LM budget of each start |
| `cfg.init.reject_rounds` | `6` | blind rejection rounds; converges in ~4 |
| `cfg.init.reject_track_rms` | `0.8` | a track is kept while its normal RMS is below this [px] |
| `cfg.init.reject_obs_px` | `1.5` | an observation is kept while its residual is below this [px] |
| `cfg.init.reject_iterations` | `30` | LM budget of each rejection round |
| `cfg.init.rounds` | `2` | re-association rounds over the window |
| `cfg.init.min_obs` | `8` | observations a landmark needs to enter a global adjustment |
| `cfg.init.adjust_iterations` | `40` | LM budget of the global adjustment of a re-association pass |
| `cfg.init.prune_iterations` | `8` | – |
| `cfg.init.prune_subsample` | `4` | – |
| `cfg.init.prune_keep` | `2` | – |
| `cfg.init.thin_every` | `1` | – |
| `cfg.init.reject_stop_frac` | `1e-3` | – |
| `cfg.closure.every_s` | `2.0` | attempt spacing [s] |
| `cfg.closure.t_hidden_s` | `15.0` | a landmark unseen this long is hidden |
| `cfg.closure.min_obs` | `5` | observations a landmark needs to vote |
| `cfg.closure.min_hidden` | `6` | hidden landmarks needed for an attempt |
| `cfg.closure.scales` | `0.90 : 0.0025 : 1.10` | candidate rate scales |
| `cfg.closure.gate_normal_px` | `4.0` | claim gates, looser than the loop's (the prediction carries the phase error) |
| `cfg.closure.gate_tangent_px` | `10.0` | – |
| `cfg.closure.shifts_px` | `[0 0; -6 0; 6 0; 0 -6; 0 6]` | image shifts that absorb a small translation error |
| `cfg.closure.max_passes` | `2` | re-association passes after the vote |
| `cfg.closure.verify_tol` | `0.0025` | verification vote within this of 1 ends the passes |
| `cfg.filter.radius_m` | `0.15` | neighbourhood radius [m] |
| `cfg.filter.min_neighbours` | `8` | neighbours needed to decide |
| `cfg.filter.tolerance_m` | `0.03` | distance to the local plane that flags a landmark [m] |
| `cfg.prog.local_every_s` | `cfg.traj.knot_spacing_s` | DERIVED: one local adjustment per new knot |
| `cfg.prog.local_window_s` | `3 * cfg.traj.knot_spacing_s` | DERIVED: the knots a cubic B-spline segment touches |
| `cfg.prog.global_growth` | `1.25` | FIXED: global adjustment when the observations grow by 25 %; 1.10 insensitive |
| `cfg.prog.flow_half_step_s` | `cfg.data.slice_s / 2` | DERIVED: finite difference over one slice |
| `cfg.prog.gate_normal_px` | `GATE_PX` | – |
| `cfg.prog.gate_tangent_px` | `cfg.surface.cell_px` | DERIVED: an edge fragment is one surface cell long |
| `cfg.prog.image_margin_px` | `cfg.prog.gate_tangent_px` | DERIVED: an off-image prediction can still reach events one gate away |
| `cfg.prog.min_normal_cos` | `0.5` | FIXED: edge orientation within 60 deg |
| `cfg.prog.min_claim_events` | `MIN_EVENTS` | – |
| `cfg.prog.correction_iterations` | `3` | FIXED: in-slice motion correction budget (runs every slice) |
| `cfg.prog.local_iterations` | `LM_ITERS` | – |
| `cfg.prog.global_iterations` | `LM_ITERS` | – |
| `cfg.prog.cand_gate_px` | `cfg.track.gate_px` | – |
| `cfg.prog.cand_max_gap_s` | `MAX_GAP_S` | – |
| `cfg.prog.cand_min_events` | `cfg.track.min_events` | – |
| `cfg.prog.seed_cell_px` | `cfg.track.seed_cell_px` | – |
| `cfg.prog.cand_min_samples` | `12` | FIXED: samples before triangulating; 8 insensitive, 20 loses coverage |
| `cfg.prog.cand_min_turn_deg` | `8.0` | FIXED: viewing baseline [deg]; 5 and 12 insensitive |
| `cfg.prog.cand_min_depth` | `cfg.adjust.min_depth` | – |
| `cfg.prog.cand_max_rms_px` | `MAX_RMS_PX` | – |
| `cfg.final.min_obs` | `MIN_OBS` | – |
| `cfg.final.iterations` | `[LM_ITERS LM_ITERS]` | – |
| `cfg.final.max_point_rms_px` | `MAX_RMS_PX` | – |
| `cfg.final.revisit_fraction` | `0.8` | FIXED: diagnostic only ("revisited" flag) |

---
*Generated by `documentation/_tools/make_docs.py` from `config.m` and `documentation/_src/config.txt`.*
