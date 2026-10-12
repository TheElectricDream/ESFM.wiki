# prog.reassociate

*File `+prog/reassociate.m` · 50 lines · package `+prog`*

| 🔬 **Novel In This Pipeline** |
| --- |
| Re-association under a held motion. Once the motion is right, a landmark that returns after being hidden is claimed under its old id, so the map carries associations across revolutions without any explicit loop-closure matching; the rebuilt map then lets a single global adjustment correct the motion with those long associations. |

## What It Does

Rebuilds the map under a given motion and then refines motion and map together: the seed tracks are triangulated under the motion and refined as landmarks, the events of the pass are associated with the motion held ([[prog.locked_pass|prog-locked_pass]]), and one global adjustment with everything free follows. It serves twice: in the initialisation rounds over the first 48 s, and after the offline closure over the whole recording.

## Line By Line

Every line of the file, in order. The code is quoted from the file itself.

### 1. Signature And Help

*Lines 1–25*

```matlab
%-----%
function [map, info] = reassociate(ev, trajectory, seed, t_from, t_end, cfg, cam)
    %   This function rebuilds the map under a given motion and then
    %   refines motion and map together. The seed tracks are triangulated
    %   under the motion and refined as landmarks, the events of
    %   [T_FROM, T_END] are associated with the motion held
    %   (prog.locked_pass), and one global adjustment with everything
    %   free follows. It serves twice: in the initialisation rounds over
    %   the initialisation window, and after the offline closure over the
    %   whole recording.
    %
    %   Inputs:
    %       EV -> Struct, events with fields t, x, y, flow, accept
    %       TRAJECTORY -> Struct, the motion to rebuild under
    %       SEED -> Struct with fields slice_times, fi, ii, uv, nn, ntracks
    %              (the seed tracks in the solver's measurement-list format)
    %       T_FROM -> Scalar, first slice centre of the pass [s]
    %       T_END -> Scalar, end of the pass [s]
    %       CFG -> Struct, full configuration
    %       CAM -> Struct, camera model
    %
    %   Outputs:
    %       MAP -> Struct, the rebuilt map with the refined trajectory
    %       INFO -> Struct, adjuster diagnostics of the global adjustment

```

Events, the motion, the seed tracks, the pass window, configuration and camera.

### 2. Seed Landmarks

*Lines 26–34*

```matlab
    % Seed landmarks: the seed tracks triangulated under the motion and
    % refined with the motion held
    [R, T] = traj.pose(trajectory, seed.slice_times);
    X0 = geom.triangulate(geom.select(R, seed.fi), T(seed.fi, :), seed.ii, seed.uv, seed.nn, ...
        seed.ntracks, cfg.warm.tangent_weight, cam);
    O0 = [seed.slice_times(seed.fi), seed.ii, seed.uv, seed.nn];
    [~, X0] = adjust.refine(trajectory, X0, O0, [], (1:seed.ntracks)', ...
        cfg.warm.adjust_iterations, cam, cfg.adjust);

```

The seed tracks' slice times give poses; [[geom.triangulate|geom-triangulate]] makes one point per seed track; [[adjust.refine|adjust-refine]] refines those points with the motion held.

### 3. Locked Pass

*Lines 35–37*

```matlab
    % Association with the motion held
    map = prog.locked_pass(ev, trajectory, X0, O0, t_from, t_end, cfg, cam);

```

[[prog.locked_pass|prog-locked_pass]] processes every slice of the window with the motion fixed.

### 4. Global Adjustment

*Lines 38–45*

```matlab
    % Global adjustment, everything free, well-observed landmarks only
    nobs = accumarray(map.O(:, 2), 1, [size(map.X, 1), 1]);
    pts  = find(nobs >= cfg.init.min_obs);
    rows = ismember(map.O(:, 2), pts);
    free = traj.select_free_parameters(trajectory, true, t_end, [], cfg.warm.free_mean_velocity);
    [map.traj, map.X, info] = adjust.refine(trajectory, map.X, map.O(rows, :), free, pts, ...
        cfg.init.adjust_iterations, cam, cfg.adjust);

```

Landmarks with at least `init.min_obs` observations and the whole motion are refined together.

### 5. Extrapolate

*Lines 46–50*

```matlab
    % Predict smoothly beyond the pass
    map.traj = traj.extrapolate(map.traj, t_end);
    map.knots_free = true;
end
%-----%
```

[[traj.extrapolate|traj-extrapolate]] continues the spline past the pass; the knots are then free for the loop.

## Parameters It Reads

From [[config|config]], with the value there and its description:

| parameter | default | meaning |
| --- | --- | --- |
| `cfg.init.adjust_iterations` | `40` | LM budget of the global adjustment of a re-association pass |
| `cfg.init.min_obs` | `8` | observations a landmark needs to enter a global adjustment |
| `cfg.warm.adjust_iterations` | `LM_ITERS` | – |
| `cfg.warm.free_mean_velocity` | `true` | Fit baseline V in global/final solves; spline models departures from it |
| `cfg.warm.tangent_weight` | `cfg.adjust.tangent_weight` | – |
## Calls

- [[adjust.refine|adjust-refine]]
- [[geom.select|geom-select]]
- [[geom.triangulate|geom-triangulate]]
- [[prog.locked_pass|prog-locked_pass]]
- [[traj.extrapolate|traj-extrapolate]]
- [[traj.pose|traj-pose]]
- [[traj.select_free_parameters|traj-select_free_parameters]]
## Called By

- [[main|main]]

---
*Generated by `documentation/_tools/make_docs.py` from `+prog/reassociate.m` and `documentation/_src/prog-reassociate.txt`.*
