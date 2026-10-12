# prog.step

*File `+prog/step.m` · 94 lines · package `+prog`*

| 🔬 **Novel In This Pipeline** |
| --- |
| Predict-claim-correct per slice with the map as the tracker. Instead of tracking 2-D features and matching them to a map afterwards, every landmark of the growing 3-D map predicts where its edge is in this slice (through the motion model), claims the events on that edge, and the claims immediately correct the recent motion before a second, better claim pass. New structure enters only through candidates that were tracked in 2-D long enough and over enough turn to triangulate. |

## What It Does

One slice of the progressive map building: warp the slice's events to its centre time, let the known landmarks claim the events that fit their predicted edges, correct the recent motion from those claims and claim again, commit the observations, advance the 2-D candidate tracks on the leftover events, promote candidates that have earned a 3-D position, and seed new candidates from the events nobody used. It uses only the current slice and the state carried in `map`.

## Line By Line

Every line of the file, in order. The code is quoted from the file itself.

### 1. Signature And Help

*Lines 1–31*

```matlab
function [map, info] = step(map, slice, tc, cfg, cam)
    %   This function processes one slice of events and updates the map.
    %   It is the unit of the progressive (eventually real-time) stage:
    %   it only uses the current slice and the state in MAP, never future
    %   data or global slice indices.
    %
    %   Stages:
    %       1. Warp events to tc                                    (Part 3)
    %       2. Predict, associate, flag ambiguity                   (Parts 3-4)
    %       3. Correct the recent motion, re-associate, commit      (Part 5)
    %       4. Track and seed 2D candidates                         (Part 6)
    %       5. Promote mature candidates to landmarks               (Part 7)
    %
    %   Inputs:
    %       MAP -> Struct from prog.create_map, current state
    %       SLICE -> Struct with fields t, x, y [E, 1] and flow [E, 2],
    %              the accepted events of this slice
    %       TC -> Scalar, slice centre time [s]
    %       CFG -> Struct, full configuration
    %       CAM -> Struct, camera model
    %
    %   Outputs:
    %       MAP -> Struct, updated state
    %       INFO -> Struct, per-slice diagnostics:
    %              explained         fraction of events claimed (NaN if
    %                                the slice is empty)
    %              matched           number of landmarks that claimed
    %              corrected         logical, the motion correction ran
    %              correction_steps  accepted LM steps in the correction
    %              n_new             number of landmarks promoted

```

The stages are listed in the help block with the part of the original design they came from.

### 2. Diagnostics

*Lines 32–34*

```matlab
    info = struct('explained', NaN, 'matched', 0, 'corrected', false, ...
                  'correction_steps', 0, 'n_new', 0);

```

Fraction of events explained, landmarks matched, whether a correction ran, its steps, promotions.

### 3. Warp Once

*Lines 35–38*

```matlab
    % 1. Warp events to tc -- independent of the motion, so done once
    [warped, direction] = prog.warp_events(slice, tc);

    %-----%
```

[[prog.warp_events|prog-warp_events]] moves every event to the slice centre along its normal flow; this does not depend on the motion estimate, so it is done once per slice.

### 4. One Search Tree

*Lines 39–46*

```matlab
    % One search tree over the warped events serves both association
    % passes (2026-10-11)
    searcher = [];
    if ~isempty(warped)
        searcher = KDTreeSearcher(warped);
    end
    %-----%

```

A KD-tree over the warped events is built once and reused by both association passes (2026-10-11).

### 5. Two Passes

*Lines 47–49*

```matlab
    % 2-3. Associate, correct the recent motion, and associate again with
    % the corrected motion
    for pass = 1:2
```

Pass 1 associates under the predicted motion; the claims correct the motion; pass 2 associates under the corrected motion.

### 6. Predict, Flag, Claim

*Lines 50–57*

```matlab
        pred      = prog.predict(map, tc, cam, cfg);
        nrm_k     = map.nrm(pred.ids, :);
        ambiguous = prog.find_ambiguous(pred, nrm_k, cfg);
        %-----%
        claims    = prog.associate(pred, warped, direction, slice, nrm_k, ...
                                   map.nobs(pred.ids), ambiguous, cfg, searcher);
        %-----%

```

[[prog.predict|prog-predict]] projects every live landmark; [[prog.find_ambiguous|prog-find_ambiguous]] flags landmarks whose predicted edges coincide with another's; [[prog.associate|prog-associate]] lets them claim events.

### 7. Update The Edge Normals

*Lines 58–62*

```matlab
        % Store the latest normal of every landmark that claimed --
        % equivalent to gold's in-loop update, since each landmark claims
        % at most once per pass and gates on its previous normal
        map.nrm(claims.rows(:, 2), :) = claims.rows(:, 5:6);

```

Each landmark that claimed stores the mean normal of its events, which gates its next claim by orientation.

### 8. Correct The Recent Motion

*Lines 63–71*

```matlab
        if pass == 1 && map.knots_free
            [map.traj, corr] = prog.correct_motion(map, claims.rows, tc, cam, cfg);
            info.corrected        = true;
            info.correction_steps = corr.accepted_steps;
        else
            break;
        end
    end

```

After the first pass, while the spline is free, [[prog.correct_motion|prog-correct_motion]] refines the recent knots from the claims; otherwise the loop ends after one pass.

### 9. Commit

*Lines 72–74*

```matlab
    % Commit the claims of the last pass
    map = prog.commit_observations(map, claims.rows);

```

[[prog.commit_observations|prog-commit_observations]] appends the last pass's claims to the map.

### 10. Explained And Matched

*Lines 75–81*

```matlab
    % Diagnostics
    if ~isempty(claims.ratio)
        map.ratio(end+1) = median(claims.ratio);
    end
    info.explained = mean(claims.used);
    info.matched   = nnz(claims.found);

```

The median predicted/measured speed ratio of the mature claims, the fraction of events claimed, the number of landmarks that claimed.

### 11. Candidates Advance

*Lines 82–85*

```matlab
    % 4. Track 2D candidates on the events no landmark claimed
    available = ~claims.used;
    [map.cand, taken] = prog.update_candidates(map.cand, warped, slice, available, tc, cfg);

```

[[prog.update_candidates|prog-update_candidates]] extends the 2-D candidate tracks with the unclaimed events.

### 12. Promote

*Lines 86–90*

```matlab
    % 5. Promote mature candidates to landmarks
    [map, promo] = prog.promote_candidates(map, tc, cam, cfg);
    info.n_new   = promo.promoted;
    info.promo   = promo;

```

[[prog.promote_candidates|prog-promote_candidates]] triangulates candidates with enough samples over enough turn and adds the good ones to the map.

### 13. Seed

*Lines 91–94*

```matlab
    % 6. Seed new candidates on the events nobody used
    map.cand    = prog.seed_candidates(map.cand, warped, slice, available & ~taken, tc, cfg);
    info.n_cand = numel(map.cand);
end
```

[[prog.seed_candidates|prog-seed_candidates]] starts new candidates on the events neither a landmark nor a candidate used.

## Calls

- [[prog.associate|prog-associate]]
- [[prog.commit_observations|prog-commit_observations]]
- [[prog.correct_motion|prog-correct_motion]]
- [[prog.find_ambiguous|prog-find_ambiguous]]
- [[prog.predict|prog-predict]]
- [[prog.promote_candidates|prog-promote_candidates]]
- [[prog.seed_candidates|prog-seed_candidates]]
- [[prog.update_candidates|prog-update_candidates]]
- [[prog.warp_events|prog-warp_events]]
## Called By

- [[main|main]]
- [[prog.locked_pass|prog-locked_pass]]

---
*Generated by `documentation/_tools/make_docs.py` from `+prog/step.m` and `documentation/_src/prog-step.txt`.*
