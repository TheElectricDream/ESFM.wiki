# warm.init_tracks

*File `+warm/init_tracks.m` · 167 lines · package `+warm`*

| 🔬 **Novel In This Pipeline** |
| --- |
| Blind multi-start initialisation with rejection rounds. The 6 s warm start of the original pipeline was ill-posed (rate 2–6°/s all within 1 % of the cost): rotation, translation and rate trade off over a short arc. A 48 s window covers more than half a turn and breaks the trade-off. The rejection rounds are the pipeline's own answer to the rate bias found on 2026-10-09: tracks that slid off their edge are removed by the solution itself. The 2026-10-11 speed-ups (pruning on a subsample, convergence stop, early stop of the rounds) cut this stage from 540 s to about 25 s without changing the result beyond the solver's own noise. |

## What It Does

Finds the target's motion from the 2-D tracks of the first 48 s with no prior map: every track is one unknown 3-D point, and the full adjuster solves the spin axis, the rate, the camera-frame centre, the drift, the spline corrections and all the points together. Several starting rates in both spin directions are tried, and the cheapest wins. Blind rejection rounds then drop the observations and tracks the solution does not explain and solve again, which recovers most of the rate bias that drifting track tails cause.

## Line By Line

Every line of the file, in order. The code is quoted from the file itself.

### 1. Signature And Help

*Lines 1–29*

```matlab
%-----%
function [trajectory, landmarks, rows] = init_tracks(rows, cfg, cam)
    %   This function initialises the motion from 2D tracks over the
    %   initialisation window. Every track is one landmark; the full
    %   adjuster solves axis, rate, centre, drift, splines and landmarks
    %   together from several starting rates (both spin directions), and
    %   the start with the lowest robust cost wins. Blind rejection rounds
    %   then drop the observations and tracks that the current solution
    %   does not explain and re-solve: tracks that have slid off their
    %   edge pull the rate low, and this recovers most of that bias.
    %
    %   Speed (2026-10-11): the tracks are thinned to every thin_every-th
    %   observation (the motion is constrained by the baseline, not by the
    %   sampling density); every start first runs prune_iterations on a
    %   further subsample and only the prune_keep cheapest starts continue
    %   on the full set; the rejection rounds stop once a round drops less
    %   than reject_stop_frac of the rows. The LM budgets are ceilings
    %   (adjust.refine stops on convergence).
    %
    %   Inputs:
    %       ROWS -> [M, 6], track observations [time, track_id, u, v, nx, ny]
    %       CFG -> Struct, full configuration (cfg.init, cfg.adjust, cfg.data)
    %       CAM -> Struct, camera model
    %
    %   Outputs:
    %       TRAJECTORY -> Struct, the initialised trajectory
    %       LANDMARKS -> [K, 3], one point per surviving track
    %       ROWS -> [M', 6], the surviving observations, track ids 1..K

```

Track rows, the configuration and the camera; returns the trajectory, one landmark per surviving track and the surviving rows. The help block records what changed for speed.

### 2. Settings And Window

*Lines 30–33*

```matlab
    icfg  = cfg.init;
    t0    = cfg.data.start_time_s;
    t_end = t0 + icfg.window_s;

```

The init section, the start time and the end of the initialisation window.

### 3. Keep Useful Tracks

*Lines 34–37*

```matlab
    % Tracks inside the window, long enough to constrain a point
    rows = rows(rows(:, 1) < t_end, :);
    rows = renumber(rows, icfg.min_track_length);

```

Rows after the window end are dropped and the tracks renumbered, keeping only tracks with at least `min_track_length` samples (a point needs a baseline).

### 4. Optional Thinning

*Lines 38–45*

```matlab
    % Thinning: every n-th observation of each track
    thin = 1;
    if isfield(icfg, 'thin_every')
        thin = max(1, round(icfg.thin_every));
    end
    if thin > 1
        rows = renumber(subsample_tracks(rows, thin), icfg.min_track_length);
    end
```

With `thin_every` above 1 only every n-th observation of each track is kept (the motion is constrained by the baseline, not by the sampling density). It is off by default because it moved the init rate by 0.3 % on ROT-NOM.

### 5. Count And Starting Centre

*Lines 46–51*

```matlab
    N = max(rows(:, 2));

    % Starting centre: the mean observed direction
    m  = (rows(:, 3:4) - cam.principal) ./ cam.focal;
    c0 = mean(m, 1);

```

The number of tracks, and the mean observed direction in normalised image coordinates as the starting guess for where the body centre is.

### 6. The Starting Rates

*Lines 52–54*

```matlab
    % Multi-start over the spin rate, both directions, from a vertical axis
    seeds = [icfg.rate_seeds_deg_s, -icfg.rate_seeds_deg_s];

```

Each seed rate is tried with both signs about the starting axis (vertical in the camera frame).

### 7. Prune The Starts On A Subsample

*Lines 55–75*

```matlab
    % Pruning: every start for a few iterations on a subsample of the
    % observations; only the cheapest continue on the full set
    prune = isfield(icfg, 'prune_iterations') && icfg.prune_iterations > 0 && ...
            icfg.prune_keep < numel(seeds);
    if prune
        rows_p = renumber(subsample_tracks(rows, icfg.prune_subsample), 2);
        N_p    = max(rows_p(:, 2));
        costs  = inf(1, numel(seeds));
        for i = 1:numel(seeds)
            [~, ~, info] = fit_start(seeds(i), rows_p, N_p, icfg.prune_iterations, c0, t0, t_end, cfg, cam);
            costs(i) = info.cost;
        end
        [~, order] = sort(costs);
        seeds_full = seeds(order(1:icfg.prune_keep));
        fprintf('  pruning (%d rows, %d iterations): costs [%s] for rates [%s] deg/s, keeping [%s]\n', ...
            size(rows_p, 1), icfg.prune_iterations, sprintf('%.4g ', costs), ...
            sprintf('%+g ', seeds), sprintf('%+g ', seeds_full));
    else
        seeds_full = seeds;
    end

```

Every start runs a few iterations on every `prune_subsample`-th observation; the `prune_keep` cheapest continue on the full data. The costs are comparable because every start sees the same subsample. A line reports the costs and the survivors.

### 8. The Full Starts

*Lines 76–85*

```matlab
    best = [];
    for r = seeds_full
        [tr, X, info] = fit_start(r, rows, N, icfg.iterations, c0, t0, t_end, cfg, cam);
        fprintf('  start %+.1f deg/s: cost %.6g, rate %.3f deg/s, %d iterations\n', ...
            r, info.cost, rad2deg(tr.omega), info.iterations);
        if isempty(best) || info.cost < best.cost
            best = struct('traj', tr, 'X', X, 'cost', info.cost);
        end
    end

```

Each surviving start is solved on all rows with the full iteration ceiling (the adjuster stops earlier on convergence); the cheapest solution is kept.

### 9. Normalise The Sign

*Lines 86–95*

```matlab
    % Express a negative-rate solution as a positive rate about the
    % opposite axis
    trajectory = best.traj;
    landmarks  = best.X;
    if trajectory.omega < 0
        trajectory.a     = -trajectory.a;
        trajectory.omega = -trajectory.omega;
        trajectory.k     = -trajectory.k;
    end

```

A negative rate about an axis is the same motion as a positive rate about the opposite axis; the convention is a positive rate, so the axis and the angular spline flip.

### 10. Rejection Rounds

*Lines 96–100*

```matlab
    % Blind rejection rounds under the current solution
    stop_frac = 0;
    if isfield(icfg, 'reject_stop_frac')
        stop_frac = icfg.reject_stop_frac;
    end
```

`stop_frac` is the early-stop threshold if configured.

### 11. One Round

*Lines 101–106*

```matlab
    for rr = 1:icfg.reject_rounds
        dn   = adjust.normal_residuals(trajectory, landmarks, rows, cam);
        n    = accumarray(rows(:, 2), 1, [size(landmarks, 1), 1]);
        trms = sqrt(accumarray(rows(:, 2), dn.^2, [size(landmarks, 1), 1]) ./ max(n, 1));
        keep = abs(dn) <= icfg.reject_obs_px & trms(rows(:, 2)) <= icfg.reject_track_rms;

```

The normal residual of every observation under the current solution, the RMS per track, and the keep mask: an observation within `reject_obs_px` whose track has RMS below `reject_track_rms`.

### 12. Re-solve On What Survives

*Lines 107–116*

```matlab
        rows = renumber(rows(keep, :), icfg.min_track_length);
        N = max(rows(:, 2));

        [R, T]    = traj.pose(trajectory, rows(:, 1));
        landmarks = geom.triangulate(R, T, rows(:, 2), rows(:, 3:4), rows(:, 5:6), N, ...
            cfg.adjust.tangent_weight, cam);
        free = traj.select_free_parameters(trajectory, true, t_end, [], cfg.warm.free_mean_velocity);
        [trajectory, landmarks, info] = adjust.refine(trajectory, landmarks, rows, free, (1:N)', ...
            icfg.reject_iterations, cam, cfg.adjust);

```

Survivors are renumbered, re-triangulated under the current motion and adjusted again (everything free) with the round's iteration ceiling.

### 13. Report And Early Stop

*Lines 117–126*

```matlab
        fprintf('  rejection round %d: %d of %d rows kept, %d tracks, rate %.3f deg/s, normal RMS %.3f px, %d iterations\n', ...
            rr, nnz(keep), numel(keep), N, rad2deg(trajectory.omega), info.rms, info.iterations);

        % Converged: this round dropped (almost) nothing
        if 1 - nnz(keep) / numel(keep) < stop_frac
            break;
        end
    end
end

```

The round is logged. If it dropped less than `reject_stop_frac` of the rows the solution has stabilised and the remaining rounds are skipped.

### 14. One Start

*Lines 127–144*

```matlab
function [tr, X, info] = fit_start(rate_deg_s, rows, N, iterations, c0, t0, t_end, cfg, cam)
    %   One start of the multi-start adjustment: a constant-rate guess
    %   about the axis guess, triangulation under it, then the full
    %   adjuster with everything free over the window.
    icfg     = cfg.init;
    tr       = traj.create_trajectory(t0, cfg.data.end_time_s, cfg.traj.knot_spacing_s);
    tr.a     = icfg.axis_guess(:) / norm(icfg.axis_guess);
    tr.omega = deg2rad(rate_deg_s);
    tr.c     = c0;
    tr.V     = [0 0 0];

    [R, T] = traj.pose(tr, rows(:, 1));
    X = geom.triangulate(R, T, rows(:, 2), rows(:, 3:4), rows(:, 5:6), N, ...
        cfg.adjust.tangent_weight, cam);
    free = traj.select_free_parameters(tr, true, t_end, [], cfg.warm.free_mean_velocity);
    [tr, X, info] = adjust.refine(tr, X, rows, free, (1:N)', iterations, cam, cfg.adjust);
end

```

A trajectory from the window start to the end of the recording with the configured knot spacing, the axis guess normalised, the seed rate, the starting centre and zero drift. The tracks are triangulated under this constant-rate guess, every motion parameter active in the window is freed, and the adjuster runs.

### 15. Renumber And Filter

*Lines 145–152*

```matlab
function rows = renumber(rows, min_len)
    %   Compact track ids 1..K and drop the tracks shorter than MIN_LEN.
    [~, ~, rows(:, 2)] = unique(rows(:, 2));
    len  = accumarray(rows(:, 2), 1);
    rows = rows(len(rows(:, 2)) >= min_len, :);
    [~, ~, rows(:, 2)] = unique(rows(:, 2));
end

```

Compact ids 1..K, drop tracks shorter than `min_len`, renumber again.

### 16. Every N-th Observation

*Lines 153–167*

```matlab
function rows = subsample_tracks(rows, every)
    %   Every EVERY-th observation of each track, counted in time order
    %   within the track (the first observation is always kept).
    if every <= 1
        return;
    end
    [~, ord] = sortrows(rows(:, [2 1]));
    rows  = rows(ord, :);
    first = [true; diff(rows(:, 2)) ~= 0];
    starts = find(first);
    track  = cumsum(first);
    pos    = (1:size(rows, 1))' - starts(track) + 1;
    rows   = rows(mod(pos - 1, every) == 0, :);
end
%-----%
```

Rows are sorted by track then time; the position of each row within its track is computed from the track starts; every `every`-th position is kept (the first always).

## Parameters It Reads

From [[config|config]], with the value there and its description:

| parameter | default | meaning |
| --- | --- | --- |
| `cfg.adjust.tangent_weight` | `0.15` | FIXED: along-edge/across-edge noise ratio; 0.10 and 0.25 mildly worse |
| `cfg.data.end_time_s` | `185.0` | T1 [s]: last event time used |
| `cfg.data.start_time_s` | `60.0` | T0 [s]: first event time used |
| `cfg.init.axis_guess` | `[0 -1 0]` | starting axis (vertical in the camera frame); the adjuster frees it |
| `cfg.init.iterations` | `50` | LM budget of each start |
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
| `cfg.init.thin_every` | `1` | – |
| `cfg.init.window_s` | `48.0` | initialisation window [s]; must cover >= 190 deg of rotation (6 s is ill-posed) |
| `cfg.traj.knot_spacing_s` | `1.0` | spline knot spacing [s]; shortest time scale of spin-rate changes |
| `cfg.warm.free_mean_velocity` | `true` | Fit baseline V in global/final solves; spline models departures from it |
## Calls

- [[adjust.normal_residuals|adjust-normal_residuals]]
- [[adjust.refine|adjust-refine]]
- [[geom.triangulate|geom-triangulate]]
- [[traj.create_trajectory|traj-create_trajectory]]
- [[traj.pose|traj-pose]]
- [[traj.select_free_parameters|traj-select_free_parameters]]
## Called By

- [[main|main]]

---
*Generated by `documentation/_tools/make_docs.py` from `+warm/init_tracks.m` and `documentation/_src/warm-init_tracks.txt`.*
