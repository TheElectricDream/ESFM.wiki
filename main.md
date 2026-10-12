# main

*File `main.m` · 228 lines · script*

| 🔬 **Novel In This Pipeline** |
| --- |
| The whole chain is the contribution: an offline point-cloud reconstruction of a spinning target from events alone, where the motion is a nuisance parameter. Each stage's own novelty is boxed on its page: [[surface.compute|surface-compute]], [[track.track_events|track-track_events]], [[warm.init_tracks|warm-init_tracks]], [[prog.step|prog-step]], [[prog.closure_vote|prog-closure_vote]], [[prog.plane_filter|prog-plane_filter]], [[adjust.refine|adjust-refine]]. |

## What It Does

The pipeline, stage by stage, as one script. It reads the recording, undistorts the events, computes normal flow, builds seed tracks, initialises the motion from 48 s of chunked tracks, rebuilds the map under that motion twice, runs the progressive loop to the end of the recording, closes the rotation with the summed vote and rebuilds the map under the corrected motion, refines, filters and exports. The `%% [step] Name` markers split it into the steps Event Studio runs one at a time; they are plain comments to MATLAB (and work with Run Section).

## Line By Line

Every line of the file, in order. The code is quoted from the file itself.

### 1. Preamble

*Lines 1–34*

```matlab
clear;
clc;
close all;

%% HAS BEEN REVIEWED

% Random definitions I need because I am stupid and these are fundamentals
% in the field.
%
%   LANDMARKS -> Estimated 3D points, fixed to the body of the spacecraft.
%
%   OBSERVATIONS -> A single 3D measurement of ONE landmark at ONE time. In
%   other words, a row of observations [time, landmark_id, u, v, nx, ny]
%   says 'at "time", this landmark's edge appeared at pixel (u,v) with an
%   image normal (nx, ny)'
%
%   TRACK -> A sequence of observations of the same feature over time, in
%   the image only. A track is NOT a landmark, it only becomes one when
%   triangulation converts its 2D hisotry into a single 3D point.
%
%   WHITEN -> Scaling an error by its assumed measurement uncertainty
%
%   PRIOR -> Information about a parameter which does NOT come from a
%   measurement. These are parameters that indicate what I think should
%   happen even before I see data - usually these show up in a least quares
%   problem as extra residuals that don't depend on observations.

%-----%
% The pipeline is an OFFLINE reconstruction of the point cloud: the whole
% recording is read, a map is built in one forward pass, the rotation is
% closed over all revolutions at once, and the map is rebuilt under the
% corrected motion before the final refinement and the surface filter.
%-----%

```

A clean workspace and the definitions of the words used throughout (landmark, observation, track, whiten, prior), then the note that the pipeline is offline.

### 2. Configuration

*Lines 35–38*

```matlab
%% [step] Configuration
% Set up the configuration file
cfg = config();

```

[[config|config]] builds `cfg`.

### 3. Load Events

*Lines 39–44*

```matlab
%% [step] Load Events
% Load in event data
tic;
ev = io.load_events(cfg.data);
fprintf('Data Loaded: %f [sec]\n', toc);

```

[[io.load_events|io-load_events]] reads the window of the recording.

### 4. Undistort

*Lines 45–57*

```matlab
%% [step] Undistort
% Load in the calibration file
cam = io.read_calibration(cfg.camera);

% Undistort the pixels using the calibration file
tic;
xy = geom.undistort_equidistant([ev.x ev.y], cam);
fprintf('Data Calibrated: %f [sec]\n', toc);

% Update the event structure
ev.x = xy(:,1);
ev.y = xy(:,2);

```

[[io.read_calibration|io-read_calibration]] reads the intrinsics and [[geom.undistort_equidistant|geom-undistort_equidistant]] moves every event into the pinhole image; the event struct takes the undistorted positions.

### 5. Surface Flow

*Lines 58–71*

```matlab
%% [step] Surface Flow
% Calculate event surfaces (accept mask + normal flow)
tic;
t0 = cfg.data.start_time_s;
t1 = cfg.data.end_time_s;

[ev.accept, ev.flow] = surface.compute(ev, cfg.surface, [t0, t1]);
                                       
% [evBaseline.accept, evBaseline.flow] = surface.compute_baseline( ...
%     ev, cfg.surface, [warmStart, cfg.data.end_time_s]);
% ev = evBaseline;

fprintf('Surfaces Computed: %f [sec]\n', toc);

```

[[surface.compute|surface-compute]] gives every event an accept flag and a normal flow. The commented lines are the baseline comparison.

### 6. Seed Tracks

*Lines 72–86*

```matlab
%% [step] Seed Tracks
%-----%
% Seed tracks over the first seconds, in the solver's measurement-list
% format. Every re-association pass starts its map from these.
tic;
seedEnd = t0 + cfg.warm.duration_s;
a = ev.accept & ev.t >= t0 & ev.t < seedEnd;
[tracks, slice_times] = track.track_events(ev.t(a), ev.x(a), ev.y(a), ev.flow(a, :), ...
    cfg.data.slice_s, cfg.track);
[obs, ~] = track.build_observations(tracks, slice_times);
[fi, ii, uv, nn] = track.flatten_observations(obs);
seed = struct('slice_times', slice_times(:), 'fi', fi, 'ii', ii, 'uv', uv, 'nn', nn, ...
              'ntracks', size(obs, 2));
fprintf('Seed Tracks Built: %f [sec]\n', toc);

```

The tracker on the first 6 s of accepted events; the tracks are turned into the solver's measurement lists ([[track.build_observations|track-build_observations]], [[track.flatten_observations|track-flatten_observations]]) and kept as `seed`: every re-association pass starts its map from them.

### 7. Initialisation

*Lines 87–97*

```matlab
%% [step] Initialisation
% Initialisation: 2D tracks in short chunks over the initialisation
% window, then the motion from a multi-start adjustment with blind
% rejection rounds (see warm.init_tracks)
tic;
initEnd = t0 + cfg.init.window_s;
rows = track.track_chunks(ev, t0, initEnd, cfg.init.chunk_s, cfg.data.slice_s, cfg.track);
[trajectory, ~, ~] = warm.init_tracks(rows, cfg, cam);
trajectory = traj.extrapolate(trajectory, initEnd);
fprintf('Initialisation - Motion From Tracks: %f [sec] (rate %.3f deg/s)\n', toc, rad2deg(trajectory.omega));

```

[[track.track_chunks|track-track_chunks]] over the 48 s window, [[warm.init_tracks|warm-init_tracks]] for the motion, [[traj.extrapolate|traj-extrapolate]] to continue the spline past the window.

### 8. Re-Association

*Lines 98–110*

```matlab
%% [step] Re-Association
% Re-association rounds over the initialisation window: the map rebuilt
% under the motion, then motion and map refined together
tic;
for r = 1:cfg.init.rounds
    [map, info] = prog.reassociate(ev, trajectory, seed, seedEnd, initEnd, cfg, cam);
    trajectory  = map.traj;
    fprintf('  round %d: %d landmarks, normal RMS %.3f px, rate %.3f deg/s\n', ...
        r, size(map.X, 1), info.rms, rad2deg(trajectory.omega));
end
fprintf('Initialisation - Re-association Rounds: %f [sec]\n', toc);
%-----%

```

Two rounds of [[prog.reassociate|prog-reassociate]] over the window: the map rebuilt under the motion, then motion and map refined together.

### 9. Progressive Loop

*Lines 111–174*

```matlab
%% [step] Progressive Loop
% We can finally start our true looping now -- noting that it is the end of
% the day and I will definitely need to circle back here
%% TO BE REVIEWED THOROUGHLY

%-----%
% The map from the initialisation rounds is the starting state; the loop
% continues from the end of the initialisation window
dt      = cfg.data.slice_s;
centers = (initEnd + dt / 2 : dt : t1 - dt / 2)';
%-----%
[acc_idx, s_first, s_last] = prog.slice_events(ev.t, ev.accept, centers, dt);

% Columns: [time, rate_deg_s, map_count, explained_fraction, matched, new]
run_log  = nan(numel(centers), 6);
t_prev   = initEnd;
tic_loop = tic;

% The spline is free to move from the first slice after the initialisation
map.knots_free = true;

% Observation count at the last global adjustment -- the next one runs
% once the map has grown by cfg.prog.global_growth. Early on, when the map
% is small, this happens every few slices; later it becomes rare.
n_at_global = size(map.O, 1);

% Start the loop
for f = 1:numel(centers)
    tc = centers(f);

    % This slice's accepted events
    s     = acc_idx(s_first(f):s_last(f));
    slice = struct('t', ev.t(s), 'x', ev.x(s), 'y', ev.y(s), 'flow', ev.flow(s, :));

    % Process the slice
    [map, info] = prog.step(map, slice, tc, cfg, cam);

    % Local adjustment: recent knots and recently seen points
    if prog.crossed(t_prev, tc, cfg.prog.local_every_s, trajectory.t0)
        [map, linfo] = prog.local_adjust(map, tc, cam, cfg);
    end

    % Global adjustment: everything, whenever the map has grown enough
    if size(map.O, 1) >= cfg.prog.global_growth * n_at_global
        t_g = tic;
        [map, ginfo] = prog.global_adjust(map, tc, cam, cfg);
        n_at_global  = size(map.O, 1);
        fprintf('  global adjustment at %.1f s: %d points, %d steps, normal RMS %.3f px (%.1f s)\n', ...
            tc, nnz(map.alive), ginfo.accepted_steps, ginfo.rms, toc(t_g));
    end

    % Log and report
    rate_now = traj.rate_deg_s(map.traj, tc);
    run_log(f, :) = [tc, rate_now, nnz(map.alive), info.explained, info.matched, info.n_new];

    if prog.crossed(t_prev, tc, 10, trajectory.t0)  % progress every 10 s
        fprintf('t = %.1f s: map %d, matched %d, explained %.0f %%, rate %.3f deg/s, rows %d (%.0f s)\n', ...
            tc, nnz(map.alive), info.matched, 100 * info.explained, rate_now, ...
            size(map.O, 1), toc(tic_loop));
    end

    t_prev = tc;
end

```

The slices from the end of the window to the end of the recording ([[prog.slice_events|prog-slice_events]]); per slice [[prog.step|prog-step]], a local adjustment every knot spacing ([[prog.local_adjust|prog-local_adjust]]), a global adjustment when the map grew by a quarter ([[prog.global_adjust|prog-global_adjust]]); a log row per slice and a progress line every 10 s.

### 10. Closure

*Lines 175–199*

```matlab
%% [step] Closure
%-----%
% Offline closure: one rate scale for the whole recording from the summed
% votes of the hidden landmarks, the rotation history scaled by it, the
% map rebuilt under the corrected motion, and a verification vote. If the
% verification is still off, the correction is applied once more.
tic;
[scale, votes, scales] = prog.closure_vote(map, ev, cfg, cam);
fprintf('Closure - Vote: scale %+.2f %% (%d attempts)\n', 100 * (scale - 1), nnz(any(isfinite(votes), 2)));
for pass = 1:cfg.closure.max_passes
    trajectory       = map.traj;
    trajectory.omega = scale * trajectory.omega;
    trajectory.k     = scale * trajectory.k;

    [map, info] = prog.reassociate(ev, trajectory, seed, seedEnd, t1, cfg, cam);
    [scale, votes] = prog.closure_vote(map, ev, cfg, cam);
    fprintf('Closure - Pass %d: %d landmarks, normal RMS %.3f px, rate %.3f deg/s, verification %+.2f %%\n', ...
        pass, size(map.X, 1), info.rms, rad2deg(map.traj.omega), 100 * (scale - 1));
    if abs(scale - 1) <= cfg.closure.verify_tol
        break;
    end
end
fprintf('Closure: %f [sec]\n', toc);
%-----%

```

[[prog.closure_vote|prog-closure_vote]] picks the rate scale; the rotation history is scaled by it, the map rebuilt by [[prog.reassociate|prog-reassociate]] over the whole recording, and a verification vote decides whether to apply the correction once more.

### 11. Refine, Filter And Export

*Lines 200–226*

```matlab
%% [step] Refine, Filter & Export
% Final refinement, packaging, export
tic;
final  = prog.final_refinement(map, cfg.data.end_time_s, cam, cfg);

%-----%
% Surface filter: landmarks off the local plane of their neighbours are
% dropped from the result, with their observations
scale_m = prog.calibrate_scale(final.X(final.keep, :), final.keep, cfg.output);
[flag, ~] = prog.plane_filter(scale_m.m_per_unit * final.X(final.keep, :), cfg.filter);
final.keep = final.keep(~flag);
in_keep    = ismember(final.O(:, 2), final.keep);
final.O    = final.O(in_keep, :);
final.dn   = final.dn(in_keep);
final.revisit = final.revisit(~flag);
fprintf('Surface Filter: %d of %d landmarks dropped\n', nnz(flag), numel(flag));

result = prog.package_result(final, map, run_log, cam, cfg);
%-----%
io.export_result(result, cfg.output.dir);
fprintf('Final Refinement and Export: %f [sec]\n', toc);

fprintf('Final: %d of %d landmarks kept, %d observations, normal RMS %.3f px, %d revisited\n', ...
    size(result.X, 1), size(map.X, 1), size(result.O, 1), result.normal_rms_px, nnz(result.revisited));
fprintf('Mean spin %.4f deg/s, axis [%.4f %.4f %.4f]\n', rad2deg(result.traj.omega), result.traj.a);
fprintf('Scale %.4f m/unit (%s)\n', result.scale.m_per_unit, result.scale.method);

```

[[prog.final_refinement|prog-final_refinement]], the metric scale ([[prog.calibrate_scale|prog-calibrate_scale]]), the surface filter ([[prog.plane_filter|prog-plane_filter]]) applied to the kept landmarks and their observations, [[prog.package_result|prog-package_result]] and [[io.export_result|io-export_result]]; the summary lines.

### 12. Inspect

*Lines 227–228*

```matlab
%% [step] Inspect (Figure)
viz.inspect_reconstruction(result);
```

[[viz.inspect_reconstruction|viz-inspect_reconstruction]] checks and plots the result.

## Parameters It Reads

From [[config|config]], with the value there and its description:

| parameter | default | meaning |
| --- | --- | --- |
| `cfg.closure.max_passes` | `2` | re-association passes after the vote |
| `cfg.closure.verify_tol` | `0.0025` | verification vote within this of 1 ends the passes |
| `cfg.data.end_time_s` | `185.0` | T1 [s]: last event time used |
| `cfg.data.slice_s` | `0.1` | FIXED: batch length [s]; 0.05 insensitive (latency/compute choice) |
| `cfg.data.start_time_s` | `60.0` | T0 [s]: first event time used |
| `cfg.init.chunk_s` | `10.0` | tracks run in chunks of this length so none slides far along its edge |
| `cfg.init.rounds` | `2` | re-association rounds over the window |
| `cfg.init.window_s` | `48.0` | initialisation window [s]; must cover >= 190 deg of rotation (6 s is ill-posed) |
| `cfg.output.dir` | `fullfile(pwd, 'output_current')` | – |
| `cfg.prog.global_growth` | `1.25` | FIXED: global adjustment when the observations grow by 25 %; 1.10 insensitive |
| `cfg.prog.local_every_s` | `cfg.traj.knot_spacing_s` | DERIVED: one local adjustment per new knot |
| `cfg.warm.duration_s` | `6.0` | seed-track window [s]; the first slices of every re-association pass |
## Calls

- [[geom.undistort_equidistant|geom-undistort_equidistant]]
- [[io.export_result|io-export_result]]
- [[io.load_events|io-load_events]]
- [[io.read_calibration|io-read_calibration]]
- [[prog.calibrate_scale|prog-calibrate_scale]]
- [[prog.closure_vote|prog-closure_vote]]
- [[prog.crossed|prog-crossed]]
- [[prog.final_refinement|prog-final_refinement]]
- [[prog.global_adjust|prog-global_adjust]]
- [[prog.local_adjust|prog-local_adjust]]
- [[prog.package_result|prog-package_result]]
- [[prog.plane_filter|prog-plane_filter]]
- [[prog.reassociate|prog-reassociate]]
- [[prog.slice_events|prog-slice_events]]
- [[prog.step|prog-step]]
- [[surface.compute|surface-compute]]
- [[surface.compute_baseline|surface-compute_baseline]]
- [[track.build_observations|track-build_observations]]
- [[track.flatten_observations|track-flatten_observations]]
- [[track.track_chunks|track-track_chunks]]
- [[track.track_events|track-track_events]]
- [[traj.extrapolate|traj-extrapolate]]
- [[traj.rate_deg_s|traj-rate_deg_s]]
- [[viz.inspect_reconstruction|viz-inspect_reconstruction]]
- [[warm.init_tracks|warm-init_tracks]]

---
*Generated by `documentation/_tools/make_docs.py` from `main.m` and `documentation/_src/main.txt`.*
