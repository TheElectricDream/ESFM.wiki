# prog.closure_vote

*File `+prog/closure_vote.m` · 140 lines · package `+prog`*

| 🔬 **Novel In This Pipeline** |
| --- |
| Offline rate-scale closure by summed votes. A hidden landmark's phase error grows with its age, so the vote is over a RATE scale, not a phase offset, and it is summed over the recording instead of being accepted per attempt: this removed the "alias lottery" of the online closure, where a few votes decided which 5° alias was accepted (ROT-NOM 12.4° → 1.05° with no accepted closure at all). Image shifts of ±6 px absorb a small translation error. Since 2026-10-11 one search tree per attempt serves all 81 scales × 5 shifts and the gates run for every (landmark, scale, shift, event) pair at once, 8× faster with bit-identical votes. |

## What It Does

Closes the rotation over the whole recording at once. At every attempt time (every 2 s), the landmarks that have been hidden for a while are projected under the trajectory with its rotation history scaled by each candidate rate scale (±10 % in 0.25 % steps), and the number of them that find events to claim is the vote for that scale. Summed over all attempts, the true scale collects votes everywhere, while a landmark that lands one solar-cell pitch off votes for a different scale at every age and smears out. Nothing is accepted here; `main.m` applies the winning scale and rebuilds the map.

## The Idea In Equations

For a hidden landmark first seen at age `age = tc − t_first`, scaling the rate by s changes its predicted angle at tc by `(s − 1)·ω·age`. The landmark votes for s if, projected under that angle, at least `min_claim_events` events pass the same four gates as in [[prog.associate|prog-associate]] (looser normal and tangent gates). The score of s is the sum over attempts of the maximum over shifts of the number of voting landmarks.

## Line By Line

Every line of the file, in order. The code is quoted from the file itself.

### 1. Signature And Help

*Lines 1–31*

```matlab
%-----%
function [scale, votes, scales, attempts] = closure_vote(map, ev, cfg, cam)
    %   This function closes the rotation over the whole recording at
    %   once. At every attempt time the landmarks hidden for a while are
    %   projected under the trajectory with its rotation history scaled by
    %   each candidate scale, and the number of them that claim events is
    %   the vote for that scale. A landmark's phase error grows with its
    %   age, so the vote is over a rate scale, not a phase offset. The
    %   votes are summed over all attempts: the true scale collects votes
    %   at every attempt, while a landmark that lands one solar-cell pitch
    %   off corresponds to a different scale at every age and attempt and
    %   smears out. Nothing is accepted or committed here.
    %
    %   Speed (2026-10-11): one search tree per attempt serves every scale
    %   and shift, and the claim gates are tested for all (landmark,
    %   scale, shift, event) pairs at once. The votes are those of the
    %   per-combination loop it replaces.
    %
    %   Inputs:
    %       MAP -> Struct, reconstruction state after the loop
    %       EV -> Struct, events with fields t, x, y, flow, accept
    %       CFG -> Struct, full configuration (cfg.closure, cfg.prog)
    %       CAM -> Struct, camera model
    %
    %   Outputs:
    %       SCALE -> Scalar, the rate scale with the most votes
    %       VOTES -> [A, S], votes per attempt and scale (NaN where no
    %              attempt was possible)
    %       SCALES -> [1, S], the candidate scales
    %       ATTEMPTS -> [A, 1], attempt times [s]

```

The map after the loop, the events, configuration and camera; returns the winning scale, the vote matrix, the scales and the attempt times.

### 2. Scales And Attempts

*Lines 32–37*

```matlab
    ccfg   = cfg.closure;
    scales = ccfg.scales(:)';
    n_sc   = numel(scales);
    t_from = cfg.data.start_time_s + cfg.init.window_s;
    attempts = (t_from : ccfg.every_s : cfg.data.end_time_s)';

```

The candidate scales and the attempt times from the end of the initialisation window to the end of the recording.

### 3. First And Last Sight Of Every Landmark

*Lines 38–43*

```matlab
    tr = map.traj;
    N  = size(map.X, 1);
    first_seen = accumarray(map.O(:, 2), map.O(:, 1), [N, 1], @min, inf);
    last_seen  = accumarray(map.O(:, 2), map.O(:, 1), [N, 1], @max, -inf);
    alive      = find(map.alive & map.nobs >= ccfg.min_obs);

```

From the observations; the landmarks allowed to vote are the live ones with enough observations.

### 4. Constants

*Lines 44–51*

```matlab
    dt   = cfg.data.slice_s;
    h    = cfg.prog.flow_half_step_s;
    sz   = cam.image_size;
    mg   = cfg.prog.image_margin_px;
    Sh   = ccfg.shifts_px;
    n_sh = size(Sh, 1);
    min_claim = cfg.prog.min_claim_events;

```

Slice length, the half step for the predicted flow, image size and margin, the shifts, and the claim threshold.

### 5. Loop Over Attempts

*Lines 52–55*

```matlab
    votes = nan(numel(attempts), n_sc);
    for a = 1:numel(attempts)
        tc = attempts(a);

```

A row of NaN per attempt until it is evaluated.

### 6. Hidden Landmarks

*Lines 56–62*

```matlab
        % Hidden landmarks: unseen for t_hidden, with a history
        hidden = alive(last_seen(alive) < tc - ccfg.t_hidden_s & isfinite(last_seen(alive)));
        L = numel(hidden);
        if L < ccfg.min_hidden
            continue;
        end

```

Landmarks unseen for `t_hidden_s` before this attempt; too few and the attempt is skipped.

### 7. The Attempt's Events

*Lines 63–72*

```matlab
        % This slice's events, warped to tc, indexed once for every
        % scale and shift
        s = find(ev.accept & ev.t >= tc - dt / 2 & ev.t < tc + dt / 2);
        if numel(s) < ccfg.min_hidden
            continue;
        end
        slice = struct('t', ev.t(s), 'x', ev.x(s), 'y', ev.y(s), 'flow', ev.flow(s, :));
        [warped, direction] = prog.warp_events(slice, tc);
        searcher = KDTreeSearcher(warped);

```

The accepted events of the slice around the attempt time, warped to it, and one KD-tree over them.

### 8. The Hidden Set

*Lines 73–76*

```matlab
        X   = map.X(hidden, :);
        nrm = map.nrm(hidden, :);
        age = tc - first_seen(hidden);

```

Their coordinates, latest normals and ages.

### 9. The Unscaled Pose

*Lines 77–83*

```matlab
        theta0 = traj.angle(tr, tc);
        thp    = traj.angle(tr, tc + h);
        thm    = traj.angle(tr, tc - h);
        Tt     = traj.translation(tr, tc);
        Tp     = traj.translation(tr, tc + h);
        Tm     = traj.translation(tr, tc - h);

```

Angle and translation at the attempt time and a half step either side (for the predicted flow).

### 10. Project Under Every Scale

*Lines 84–100*

```matlab
        % Every (landmark, scale) at once; row q = l + L (s - 1)
        dq   = reshape((scales - 1) .* (tr.omega * age), [], 1);
        LS   = L * n_sc;
        Xq   = repmat(X, n_sc, 1);
        nq_l = repmat(nrm, n_sc, 1);
        [uv, Y] = geom.project(geom.rodrigues(tr.a, theta0 + dq), repmat(Tt, LS, 1), Xq, cam);
        fl = (geom.project(geom.rodrigues(tr.a, thp + dq), repmat(Tp, LS, 1), Xq, cam) - ...
              geom.project(geom.rodrigues(tr.a, thm + dq), repmat(Tm, LS, 1), Xq, cam)) / (2 * h);
        inside = Y(:, 3) > cfg.adjust.min_depth & uv(:, 1) > -mg & uv(:, 1) < sz(1) + mg & ...
                 uv(:, 2) > -mg & uv(:, 2) < sz(2) + mg;
        vis = find(inside);
        nv  = numel(vis);
        if nv == 0
            votes(a, :) = 0;
            continue;
        end

```

The angle offset of every landmark under every scale, laid out as one long vector; the projections, predicted flows and visibility of all (landmark, scale) pairs in three projection calls.

### 11. Queries Under Every Shift

*Lines 101–113*

```matlab
        % Queries: every visible (landmark, scale) under every shift; query
        % index qi = v + nv (shift - 1)
        nq = nv * n_sh;
        Q  = repmat(uv(vis, :), n_sh, 1) + repelem(Sh, nv, 1);
        nb = rangesearch(searcher, Q, ccfg.gate_tangent_px);
        cnt = cellfun('length', nb);
        qi  = repelem((1:nq)', cnt);
        ei  = horzcat(nb{:})';
        if isempty(ei)
            votes(a, :) = 0;
            continue;
        end

```

Each visible pair under each shift is one query; one range search answers them all; the neighbour lists are flattened into (query, event) pairs.

### 12. The Four Gates

*Lines 114–125*

```matlab
        % Claim gates for every (query, event) pair: on the edge line,
        % near along it, moving the predicted way, compatible orientation
        vq = vis(mod(qi - 1, nv) + 1);
        pe = warped(ei, :) - Q(qi, :);
        dd = direction(ei, :);
        ne = sum(pe .* dd, 2);
        te = pe(:, 1) .* dd(:, 2) - pe(:, 2) .* dd(:, 1);
        ok = abs(ne) < ccfg.gate_normal_px & abs(te) < ccfg.gate_tangent_px & ...
             sum(dd .* fl(vq, :), 2) > 0 & abs(sum(dd .* nq_l(vq, :), 2)) > cfg.prog.min_normal_cos;
        n_ok    = accumarray(qi(ok), 1, [nq, 1]);
        claimed = n_ok >= min_claim;

```

Across-edge and along-edge offsets in the event's frame, the direction agreement with the predicted flow, the orientation agreement with the landmark's normal; per query, the number of passing events; a query "claims" with at least `min_claim_events`.

### 13. Count The Votes

*Lines 126–135*

```matlab
        % Landmarks claiming per (scale, shift); the vote of a scale is
        % its best shift
        q_all  = (1:nq)';
        v_all  = mod(q_all - 1, nv) + 1;
        sh_all = floor((q_all - 1) / nv) + 1;
        sc_all = floor((vis(v_all) - 1) / L) + 1;
        counts = accumarray([sc_all(claimed), sh_all(claimed)], 1, [n_sc, n_sh]);
        votes(a, :) = max(counts, [], 2)';
    end

```

Each query maps back to its scale and shift; the claims are counted per (scale, shift) and each scale takes its best shift.

### 14. The Winner

*Lines 136–140*

```matlab
    total = sum(votes, 1, 'omitnan');
    [~, j] = max(total);
    scale  = scales(j);
end
%-----%
```

The scale with the largest summed vote.

## Parameters It Reads

From [[config|config]], with the value there and its description:

| parameter | default | meaning |
| --- | --- | --- |
| `cfg.adjust.min_depth` | `0.2` | FIXED: depth limit [model units, range at t0 = 1]; never active here |
| `cfg.closure.every_s` | `2.0` | attempt spacing [s] |
| `cfg.closure.gate_normal_px` | `4.0` | claim gates, looser than the loop's (the prediction carries the phase error) |
| `cfg.closure.gate_tangent_px` | `10.0` | – |
| `cfg.closure.min_hidden` | `6` | hidden landmarks needed for an attempt |
| `cfg.closure.min_obs` | `5` | observations a landmark needs to vote |
| `cfg.closure.scales` | `0.90 : 0.0025 : 1.10` | candidate rate scales |
| `cfg.closure.shifts_px` | `[0 0; -6 0; 6 0; 0 -6; 0 6]` | image shifts that absorb a small translation error |
| `cfg.closure.t_hidden_s` | `15.0` | a landmark unseen this long is hidden |
| `cfg.data.end_time_s` | `185.0` | T1 [s]: last event time used |
| `cfg.data.slice_s` | `0.1` | FIXED: batch length [s]; 0.05 insensitive (latency/compute choice) |
| `cfg.data.start_time_s` | `60.0` | T0 [s]: first event time used |
| `cfg.init.window_s` | `48.0` | initialisation window [s]; must cover >= 190 deg of rotation (6 s is ill-posed) |
| `cfg.prog.flow_half_step_s` | `cfg.data.slice_s / 2` | DERIVED: finite difference over one slice |
| `cfg.prog.image_margin_px` | `cfg.prog.gate_tangent_px` | DERIVED: an off-image prediction can still reach events one gate away |
| `cfg.prog.min_claim_events` | `MIN_EVENTS` | – |
| `cfg.prog.min_normal_cos` | `0.5` | FIXED: edge orientation within 60 deg |
## Calls

- [[geom.project|geom-project]]
- [[geom.rodrigues|geom-rodrigues]]
- [[prog.warp_events|prog-warp_events]]
- [[traj.angle|traj-angle]]
- [[traj.translation|traj-translation]]
## Called By

- [[main|main]]

---
*Generated by `documentation/_tools/make_docs.py` from `+prog/closure_vote.m` and `documentation/_src/prog-closure_vote.txt`.*
