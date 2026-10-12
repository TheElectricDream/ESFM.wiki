# prog.locked_pass

*File `+prog/locked_pass.m` · 62 lines · package `+prog`*

| ℹ️ **Standard Technique** |
| --- |
| This function implements a known method or plain bookkeeping; the novelty of the pipeline lies elsewhere. |

## What It Does

Runs the slice processing of the loop over a window with the motion held fixed: the same predict, claim, candidate tracking and promotion as [[prog.step|prog-step]], but no motion correction, and the local and global adjustments move landmarks only. With the motion right, a landmark that returns after a hidden interval is claimed under its old id.

## Line By Line

Every line of the file, in order. The code is quoted from the file itself.

### 1. Signature And Help

*Lines 1–24*

```matlab
%-----%
function map = locked_pass(ev, trajectory, landmarks, observations, t_from, t_end, cfg, cam)
    %   This function associates the events of [T_FROM, T_END] with the
    %   motion HELD at TRAJECTORY: the same slice processing as the loop
    %   (predict, claim, track and promote candidates) but no motion
    %   correction, and the local and global adjustments move landmarks
    %   only. With the motion right, a landmark that returns after a
    %   hidden interval is claimed under its old id, so the map carries
    %   associations across revolutions.
    %
    %   Inputs:
    %       EV -> Struct, events with fields t, x, y, flow, accept
    %       TRAJECTORY -> Struct, the motion to hold
    %       LANDMARKS -> [N, 3], seed landmarks
    %       OBSERVATIONS -> [M, 6], observations of the seed landmarks
    %       T_FROM -> Scalar, first slice centre [s]
    %       T_END -> Scalar, end of the pass [s]
    %       CFG -> Struct, full configuration
    %       CAM -> Struct, camera model
    %
    %   Outputs:
    %       MAP -> Struct from prog.create_map, with the landmarks and
    %              observations of the pass

```

Events, the motion, the seed landmarks and their observations, the window, configuration and camera.

### 2. A Map With Frozen Knots

*Lines 25–27*

```matlab
    map = prog.create_map(trajectory, landmarks, observations);
    map.knots_free = false;

```

[[prog.create_map|prog-create_map]] from the seeds; the spline stays frozen so [[prog.step|prog-step]] skips the correction.

### 3. Slices

*Lines 28–31*

```matlab
    dt      = cfg.data.slice_s;
    centers = (t_from + dt / 2 : dt : t_end - dt / 2)';
    [acc_idx, s_first, s_last] = prog.slice_events(ev.t, ev.accept, centers, dt);

```

Slice centres over the window and the slice index from [[prog.slice_events|prog-slice_events]].

### 4. Loop Over Slices

*Lines 32–40*

```matlab
    n_at_global = size(map.O, 1);
    t_prev      = t_from;
    for f = 1:numel(centers)
        tc    = centers(f);
        s     = acc_idx(s_first(f):s_last(f));
        slice = struct('t', ev.t(s), 'x', ev.x(s), 'y', ev.y(s), 'flow', ev.flow(s, :));

        map = prog.step(map, slice, tc, cfg, cam);

```

Each slice goes through [[prog.step|prog-step]].

### 5. Local Landmark Adjustment

*Lines 41–49*

```matlab
        % Landmarks seen in the recent window, adjusted with the motion held
        if prog.crossed(t_prev, tc, cfg.prog.local_every_s, trajectory.t0)
            in_win = map.O(:, 1) > tc - cfg.prog.local_window_s;
            pts    = unique(map.O(in_win, 2));
            rows   = in_win | ismember(map.O(:, 2), pts);
            [~, map.X] = adjust.refine(map.traj, map.X, map.O(rows, :), [], pts, ...
                cfg.prog.local_iterations, cam, cfg.adjust);
        end

```

Every knot spacing, the landmarks seen in the local window are refined (all their observations) with no motion parameters free.

### 6. Global Landmark Adjustment

*Lines 50–62*

```matlab
        % Every landmark, whenever the map has grown enough
        if size(map.O, 1) >= cfg.prog.global_growth * n_at_global
            pts  = find(map.alive);
            rows = ismember(map.O(:, 2), pts);
            [~, map.X] = adjust.refine(map.traj, map.X, map.O(rows, :), [], pts, ...
                cfg.prog.global_iterations, cam, cfg.adjust);
            n_at_global = size(map.O, 1);
        end

        t_prev = tc;
    end
end
%-----%
```

When the observations grew by the configured factor, every live landmark is refined, motion still held.

## Parameters It Reads

From [[config|config]], with the value there and its description:

| parameter | default | meaning |
| --- | --- | --- |
| `cfg.data.slice_s` | `0.1` | FIXED: batch length [s]; 0.05 insensitive (latency/compute choice) |
| `cfg.prog.global_growth` | `1.25` | FIXED: global adjustment when the observations grow by 25 %; 1.10 insensitive |
| `cfg.prog.global_iterations` | `LM_ITERS` | – |
| `cfg.prog.local_every_s` | `cfg.traj.knot_spacing_s` | DERIVED: one local adjustment per new knot |
| `cfg.prog.local_iterations` | `LM_ITERS` | – |
| `cfg.prog.local_window_s` | `3 * cfg.traj.knot_spacing_s` | DERIVED: the knots a cubic B-spline segment touches |
## Calls

- [[adjust.refine|adjust-refine]]
- [[prog.create_map|prog-create_map]]
- [[prog.crossed|prog-crossed]]
- [[prog.slice_events|prog-slice_events]]
- [[prog.step|prog-step]]
## Called By

- [[prog.reassociate|prog-reassociate]]

---
*Generated by `documentation/_tools/make_docs.py` from `+prog/locked_pass.m` and `documentation/_src/prog-locked_pass.txt`.*
