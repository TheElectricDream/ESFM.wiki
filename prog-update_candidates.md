# prog.update_candidates

*File `+prog/update_candidates.m` · 124 lines · package `+prog`*

| ℹ️ **Standard Technique** |
| --- |
| This function implements a known method or plain bookkeeping; the novelty of the pipeline lies elsewhere. |

## What It Does

Extends the 2-D candidate tracks with the events no landmark claimed: each candidate predicts its position with constant velocity, gathers the available warped events in a small disc that move its way, and updates a Kalman filter on position and velocity from their centroid and mean normal flow. Candidates that miss too many consecutive slices are dropped. It is the in-loop version of [[track.track_events|track-track_events]].

## Line By Line

Every line of the file, in order. The code is quoted from the file itself.

### 1. Signature And Help

*Lines 1–25*

```matlab
function [cand, taken] = update_candidates(cand, warped, slice, available, tc, cfg)
    %   This function extends the 2D candidate tracks using the events no
    %   landmark claimed. Each candidate predicts its position at TC with
    %   constant image velocity, gathers the available warped events in a
    %   small disc around the prediction that move the candidate's way,
    %   and updates a Kalman filter on position and velocity from their
    %   centroid and their mean normal flow. Candidates that miss too many
    %   consecutive slices are dropped.
    %
    %   Inputs:
    %       CAND -> Struct array, candidates (fields x, y, vx, vy, t,
    %              hist, miss, n, P)
    %       WARPED -> [E, 2], event positions warped to tc
    %       SLICE -> Struct with fields t, x, y [E, 1] and flow [E, 2]
    %       AVAILABLE -> [E, 1], logical, events no landmark claimed
    %       TC -> Scalar, slice centre time [s]
    %       CFG -> Struct, full configuration
    %
    %   Outputs:
    %       CAND -> Struct array, updated candidates (dropped ones removed)
    %       TAKEN -> [E, 1], logical, events used by a candidate this slice
    %
    %   Each history row is [tc, x, y, nx, ny]: the FILTERED position at
    %   the slice centre, and the mean normal of the events used.
    
```

Candidates, the warped events, the raw slice, the availability mask, the time and the configuration; each history row is the filtered position at the slice centre with the events' mean normal.

### 2. Nothing Taken Yet

*Lines 26–32*

```matlab
    E = size(warped, 1);
    taken = false(E, 1);
    
    if isempty(cand)
        return;
    end
    
```

No events used; no candidates means nothing to do.

### 3. Allowed Misses

*Lines 33–36*

```matlab
    % Consecutive misses allowed, from the configured gap in seconds
    max_miss = round(cfg.prog.cand_max_gap_s / cfg.data.slice_s);
    
    %-----%
```

The gap in seconds divided by the slice length.

### 4. Kalman Matrices

*Lines 37–46*

```matlab
    % Kalman filter on (x, y, vx, vy): constant velocity over one slice
    % with an acceleration noise of cfg.track.q_acc, the same model as
    % track.track_events
    tcfg = cfg.track;
    d = cfg.data.slice_s;
    F = [1 0 d 0; 0 1 0 d; 0 0 1 0; 0 0 0 1];
    q = tcfg.q_acc^2;
    Q = q * [d^4/4 0 d^3/2 0; 0 d^4/4 0 d^3/2; d^3/2 0 d^2 0; 0 d^3/2 0 d^2];
    D = geom.unit_rows(slice.flow);
    
```

The same constant-velocity model and acceleration noise as the tracker; `D` is the unit flow direction per event.

### 5. Predict

*Lines 47–60*

```matlab
    % Predict every candidate at tc (every slice is processed, so one step)
    n_c  = numel(cand);
    pred = zeros(n_c, 2);
    for i = 1:n_c
        st = F * [cand(i).x; cand(i).y; cand(i).vx; cand(i).vy];
        cand(i).P  = F * cand(i).P * F' + Q;
        cand(i).x  = st(1);
        cand(i).y  = st(2);
        cand(i).vx = st(3);
        cand(i).vy = st(4);
        cand(i).t  = tc;
        pred(i, :) = st(1:2)';
    end
    
```

Each candidate advances one slice with its covariance grown by the process noise.

### 6. Neighbours

*Lines 61–68*

```matlab
    % Available events near each prediction (indices into POOL)
    pool = find(available);
    if ~isempty(pool)
        near_all = rangesearch(warped(pool, :), pred, cfg.prog.cand_gate_px);
    else
        near_all = repmat({zeros(1, 0)}, n_c, 1);
    end
    
```

A range search over the available events only, within the candidate gate.

### 7. Order

*Lines 69–72*

```matlab
    % Older candidates claim first
    ages = arrayfun(@(c) size(c.hist, 1), cand);
    [~, order] = sort(ages, 'descend');
    
```

By history length, descending.

### 8. Update Loop

*Lines 73–76*

```matlab
    keep = true(n_c, 1);
    for i = order
        c = cand(i);
    
```

Each candidate in turn.

### 9. Direction Gate

*Lines 77–84*

```matlab
        % Nearby events not already used, moving the candidate's way
        ids = pool(near_all{i});
        ids = ids(:);
        ids = ids(~taken(ids));
        if ~isempty(ids)
            ids = ids(D(ids, :) * c.n' > tcfg.cos_edge);
        end
    
```

Neighbours not yet taken, with a flow direction within the cosine threshold of the candidate's normal.

### 10. Enough Events: Kalman Update

*Lines 85–112*

```matlab
        if numel(ids) >= cfg.prog.cand_min_events
            taken(ids) = true;
    
            % Measurements: the centroid offset in both directions, and
            % the events' normal flow as the velocity across the edge
            n_meas = geom.unit_rows(mean(D(ids, :), 1));
            pe     = warped(ids, :) - pred(i, :);
            zv     = mean(slice.flow(ids, :) * n_meas');
            sig_v  = max(tcfg.sigma_v_floor, tcfg.sigma_v_rel * abs(zv));
            H  = [1 0 0 0; 0 1 0 0; 0 0 n_meas];
            R  = diag([tcfg.sigma_n^2, tcfg.sigma_n^2, sig_v^2]);
            zz = [mean(pe, 1)'; zv - [c.vx c.vy] * n_meas'];
    
            S  = H * c.P * H' + R;
            K  = c.P * H' / S;
            st = [pred(i, :)'; c.vx; c.vy] + K * zz;
            c.P = (eye(4) - K * H) * c.P;
            c.P = (c.P + c.P') / 2;
            c.x  = st(1);
            c.y  = st(2);
            c.vx = st(3);
            c.vy = st(4);
            c.n  = n_meas;
            c.t  = tc;
    
            % Record the filtered position and the events' mean normal
            c.hist(end+1, :) = [tc, c.x, c.y, n_meas];
            c.miss = 0;
```

The events are taken; the measurement is the centroid offset and the mean normal-flow speed along the new normal; the standard Kalman update follows with the velocity noise scaled by the measured speed; the state, normal and time are stored and a history row appended; the miss counter resets.

### 11. Miss

*Lines 113–116*

```matlab
        else
            c.miss = c.miss + 1;
        end
    
```

No update, one more miss.

### 12. Keep Or Drop

*Lines 117–121*

```matlab
        keep(i) = c.miss <= max_miss;
        cand(i) = c;
    end
    %-----%
    
```

Candidates within the allowed misses survive.

### 13. Drop The Rest

*Lines 122–124*

```matlab
    cand = cand(keep);

end
```

Compact the array.

## Parameters It Reads

From [[config|config]], with the value there and its description:

| parameter | default | meaning |
| --- | --- | --- |
| `cfg.data.slice_s` | `0.1` | FIXED: batch length [s]; 0.05 insensitive (latency/compute choice) |
| `cfg.prog.cand_gate_px` | `cfg.track.gate_px` | – |
| `cfg.prog.cand_max_gap_s` | `MAX_GAP_S` | – |
| `cfg.prog.cand_min_events` | `cfg.track.min_events` | – |
| `cfg.track.cos_edge` | `cosd(20)` | FIXED: claimed events move within 20 deg of the track's normal (signed); 35 worse |
| `cfg.track.q_acc` | `40` | FIXED: process noise, image acceleration [px/s^2] |
| `cfg.track.sigma_n` | `1.0` | FIXED: centroid measurement noise [px] |
| `cfg.track.sigma_v_floor` | `1.0` | FIXED: normal-flow velocity measurement noise, floor [px/s] |
| `cfg.track.sigma_v_rel` | `0.3` | FIXED: ... relative part |
## Calls

- [[geom.unit_rows|geom-unit_rows]]
## Called By

- [[prog.step|prog-step]]

---
*Generated by `documentation/_tools/make_docs.py` from `+prog/update_candidates.m` and `documentation/_src/prog-update_candidates.txt`.*
