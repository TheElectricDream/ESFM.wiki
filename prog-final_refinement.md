# prog.final_refinement

*File `+prog/final_refinement.m` · 58 lines · package `+prog`*

| ℹ️ **Standard Technique** |
| --- |
| This function implements a known method or plain bookkeeping; the novelty of the pipeline lies elsewhere. |

## What It Does

The offline refinement after the loop: everything is refined with the well-observed landmarks, landmarks that reproject poorly are dropped, and the survivors are refined again. It uses the whole run, so its trajectory is a smoothed offline estimate.

## Line By Line

Every line of the file, in order. The code is quoted from the file itself.

### 1. Signature And Help

*Lines 1–24*

```matlab
function final = final_refinement(map, end_time_s, cam, cfg)
    %   This function performs the offline refinement after the loop:
    %   refine everything with well-observed landmarks, drop landmarks
    %   that reproject poorly, and refine the survivors again. It uses
    %   the whole run, so its trajectory is a smoothed OFFLINE estimate,
    %   not what a real-time system would have had.
    %
    %   Inputs:
    %       MAP -> Struct, reconstruction state after the loop
    %       END_TIME_S -> Scalar, end of the reconstruction interval [s]
    %       CAM -> Struct, camera model
    %       CFG -> Struct, full configuration
    %
    %   Outputs:
    %       FINAL -> Struct with fields:
    %              traj     refined trajectory
    %              X        [N, 3], all landmarks (only KEEP rows refined)
    %              keep     [K, 1], IDs of the landmarks kept
    %              O        [M, 6], observations of the kept landmarks
    %                       (original IDs)
    %              dn       [M, 1], normal residuals of O [px]
    %              revisit  [K, 1], logical, seen over most of a rotation
    %              info     [1, 2] struct, adjuster diagnostics per pass
    
```

The map after the closure, the end time, camera and configuration; the output fields are listed.

### 2. Start From The Map

*Lines 25–28*

```matlab
    tr = map.traj;
    X  = map.X;
    N  = size(X, 1);
    
```

Trajectory, points and count.

### 3. Free Everything

*Lines 29–31*

```matlab
    % Everything free, over the whole run
    free = traj.select_free_parameters(tr, true, end_time_s, [], cfg.warm.free_mean_velocity);
    
```

Mean motion and the spline over the whole interval.

### 4. First Pass

*Lines 32–36*

```matlab
    % Pass 1: well-observed landmarks only
    keep = find(map.nobs >= cfg.final.min_obs);
    O    = map.O(ismember(map.O(:, 2), keep), :);
    [tr, X, info1] = adjust.refine(tr, X, O, free, keep, cfg.final.iterations(1), cam, cfg.adjust);
    
```

Landmarks with at least `final.min_obs` observations, and their observations, through [[adjust.refine|adjust-refine]].

### 5. Drop Bad Landmarks

*Lines 37–44*

```matlab
    % Drop landmarks that reproject poorly across their observations
    dn = adjust.normal_residuals(tr, X, O, cam);
    point_rms = sqrt(accumarray(O(:, 2), dn.^2, [N, 1]) ./ ...
        max(accumarray(O(:, 2), 1, [N, 1]), 1));
    keep = keep(point_rms(keep) < cfg.final.max_point_rms_px);
    assert(~isempty(keep), 'Final filtering removed every landmark.');
    O = O(ismember(O(:, 2), keep), :);
    
```

The RMS across-edge residual per landmark; those above `max_point_rms_px` are removed; at least one must remain.

### 6. Second Pass

*Lines 45–48*

```matlab
    % Pass 2: the survivors
    [tr, X, info2] = adjust.refine(tr, X, O, free, keep, cfg.final.iterations(2), cam, cfg.adjust);
    dn = adjust.normal_residuals(tr, X, O, cam);
    
```

Refine again with the survivors; recompute the residuals.

### 7. Revisit Flag

*Lines 49–54*

```matlab
    % Landmarks seen over most of a full rotation
    first_seen = accumarray(O(:, 2), O(:, 1), [N, 1], @min, inf);
    last_seen  = accumarray(O(:, 2), O(:, 1), [N, 1], @max, -inf);
    period     = 2 * pi / abs(tr.omega);
    revisit    = (last_seen(keep) - first_seen(keep)) > cfg.final.revisit_fraction * period;
    
```

A landmark whose observations span more than `revisit_fraction` of a period was seen over most of a turn (diagnostic only).

### 8. The Result Struct

*Lines 55–58*

```matlab
    final = struct('traj', tr, 'X', X, 'keep', keep, 'O', O, 'dn', dn, ...
        'revisit', revisit, 'info', [info1, info2]);

end
```

Trajectory, points, kept ids, observations, residuals, the flag and both passes' diagnostics.

## Parameters It Reads

From [[config|config]], with the value there and its description:

| parameter | default | meaning |
| --- | --- | --- |
| `cfg.final.iterations` | `[LM_ITERS LM_ITERS]` | – |
| `cfg.final.max_point_rms_px` | `MAX_RMS_PX` | – |
| `cfg.final.min_obs` | `MIN_OBS` | – |
| `cfg.final.revisit_fraction` | `0.8` | FIXED: diagnostic only ("revisited" flag) |
| `cfg.warm.free_mean_velocity` | `true` | Fit baseline V in global/final solves; spline models departures from it |
## Calls

- [[adjust.normal_residuals|adjust-normal_residuals]]
- [[adjust.refine|adjust-refine]]
- [[traj.select_free_parameters|traj-select_free_parameters]]
## Called By

- [[main|main]]

---
*Generated by `documentation/_tools/make_docs.py` from `+prog/final_refinement.m` and `documentation/_src/prog-final_refinement.txt`.*
