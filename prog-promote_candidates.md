# prog.promote_candidates

*File `+prog/promote_candidates.m` · 78 lines · package `+prog`*

| ℹ️ **Standard Technique** |
| --- |
| This function implements a known method or plain bookkeeping; the novelty of the pipeline lies elsewhere. |

## What It Does

Triangulates every mature candidate (enough samples, tracked while the target turned enough for a real viewing baseline) and adds it to the map as a landmark if it lies in front of the camera and reprojects well across its own history. Every mature candidate is retired after its attempt, promoted or not.

## Line By Line

Every line of the file, in order. The code is quoted from the file itself.

### 1. Signature And Help

*Lines 1–22*

```matlab
function [map, promo] = promote_candidates(map, tc, cam, cfg)
    %   This function triangulates every mature candidate -- enough
    %   samples, tracked while the target turned enough -- and adds it to
    %   the map as a landmark if it lies in front of the camera and
    %   reprojects well across its history (the turn-angle test already
    %   guarantees a real viewing baseline).
    %   Every mature candidate is retired after its attempt, promoted or
    %   not (retained gold choice).
    %
    %   Inputs:
    %       MAP -> Struct, current reconstruction state
    %       TC -> Scalar, slice centre time [s]
    %       CAM -> Struct, camera model
    %       CFG -> Struct, full configuration
    %
    %   Outputs:
    %       MAP -> Struct, with new landmarks added and mature candidates
    %              removed
    %       PROMO -> Struct, counts: attempted, promoted, and failures of
    %              each gate (fail_depth, fail_rms; a candidate can fail
    %              both)
    
```

Map, time, camera and configuration; the promotion counts.

### 2. Counts

*Lines 23–25*

```matlab
    promo = struct('attempted', 0, 'promoted', 0, ...
        'fail_depth', 0, 'fail_rms', 0);
    
```

Attempted, promoted, and the two failure modes.

### 3. No Candidates

*Lines 26–29*

```matlab
    if isempty(map.cand)
        return;
    end
    
```

Nothing to do.

### 4. Maturity

*Lines 30–40*

```matlab
    % Mature: enough samples, and the target turned enough between the
    % first and last sample (a real viewing baseline)
    mature = false(numel(map.cand), 1);
    for i = 1:numel(map.cand)
        h = map.cand(i).hist;
        if size(h, 1) >= cfg.prog.cand_min_samples
            turn = abs(traj.angle(map.traj, h(end, 1)) - traj.angle(map.traj, h(1, 1)));
            mature(i) = turn >= deg2rad(cfg.prog.cand_min_turn_deg);
        end
    end
    
```

At least `cand_min_samples` history rows, and the spin angle between the first and last sample at least `cand_min_turn_deg` (the baseline comes from the target's own rotation).

### 5. Try Each Mature Candidate

*Lines 41–45*

```matlab
    for i = find(mature)'
        h = map.cand(i).hist;
        S = size(h, 1);
        promo.attempted = promo.attempted + 1;
    
```

Its history and sample count.

### 6. Triangulate

*Lines 46–51*

```matlab
        % Triangulate one point from the whole history, with the pose at
        % each sample time
        [R, T] = traj.pose(map.traj, h(:, 1));
        X = geom.triangulate(R, T, ones(S, 1), h(:, 2:3), h(:, 4:5), 1, ...
            cfg.adjust.tangent_weight, cam);
    
```

[[geom.triangulate|geom-triangulate]] with the pose at every sample time and the sample's normal.

### 7. Reprojection Check

*Lines 52–55*

```matlab
        % Check it against its own history
        [pr, Y]   = geom.project(R, T, repmat(X, S, 1), cam);
        rms_px    = sqrt(mean(sum((h(:, 2:3) - pr) .* h(:, 4:5), 2).^2));
    
```

The point projected back at every sample time; the RMS of the across-edge error.

### 8. The Two Gates

*Lines 56–61*

```matlab
        ok_depth = min(Y(:, 3)) > cfg.prog.cand_min_depth;
        ok_rms   = rms_px < cfg.prog.cand_max_rms_px;
    
        promo.fail_depth = promo.fail_depth + ~ok_depth;
        promo.fail_rms   = promo.fail_rms   + ~ok_rms;
    
```

In front of the camera at every sample, and RMS below the limit.

### 9. Promote

*Lines 62–74*

```matlab
        if ok_depth && ok_rms
            % New landmark, with its whole history as observations
            id = size(map.X, 1) + 1;
            map.X(id, :)         = X;
            map.O                = [map.O; [h(:, 1), repmat(id, S, 1), h(:, 2:5)]];
            map.nobs(id, 1)      = S;
            map.nrm(id, :)       = h(end, 4:5);
            map.created_s(id, 1) = tc;
            map.alive(id, 1)     = true;
            promo.promoted       = promo.promoted + 1;
        end
    end
    
```

A new landmark id; its coordinates, its whole history as observations, its count, its last normal, its creation time and the alive flag.

### 10. Retire

*Lines 75–78*

```matlab
    % Retire every mature candidate, promoted or not
    map.cand = map.cand(~mature);

end
```

Mature candidates leave the candidate list.

## Parameters It Reads

From [[config|config]], with the value there and its description:

| parameter | default | meaning |
| --- | --- | --- |
| `cfg.adjust.tangent_weight` | `0.15` | FIXED: along-edge/across-edge noise ratio; 0.10 and 0.25 mildly worse |
| `cfg.prog.cand_max_rms_px` | `MAX_RMS_PX` | – |
| `cfg.prog.cand_min_depth` | `cfg.adjust.min_depth` | – |
| `cfg.prog.cand_min_samples` | `12` | FIXED: samples before triangulating; 8 insensitive, 20 loses coverage |
| `cfg.prog.cand_min_turn_deg` | `8.0` | FIXED: viewing baseline [deg]; 5 and 12 insensitive |
## Calls

- [[geom.project|geom-project]]
- [[geom.triangulate|geom-triangulate]]
- [[traj.angle|traj-angle]]
- [[traj.pose|traj-pose]]
## Called By

- [[prog.step|prog-step]]

---
*Generated by `documentation/_tools/make_docs.py` from `+prog/promote_candidates.m` and `documentation/_src/prog-promote_candidates.txt`.*
