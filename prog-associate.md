# prog.associate

*File `+prog/associate.m` · 127 lines · package `+prog`*

| 🔬 **Novel In This Pipeline** |
| --- |
| Four gates and a greedy order. An event is claimed when it lies within the normal gate of the predicted edge line, within the tangent gate along it, moves the predicted way (its flow direction agrees with the landmark's predicted image velocity) and its edge orientation matches the landmark's last normal. The gates are measured in the EVENT's own edge frame. Landmarks with more observations claim first, so a new landmark cannot steal a trusted one's events. Since 2026-10-11 all gate tests run for every (landmark, event) pair at once and the greedy loop only consumes the results; the claims are bit-identical to the original per-landmark loop. |

## What It Does

Lets each visible landmark claim the warped events that fit its predicted edge, well-observed landmarks first, each event at most once. Every successful claim becomes one observation built from the raw event positions at their mean time with the events' mean normal-flow direction as the edge normal.

## Line By Line

Every line of the file, in order. The code is quoted from the file itself.

### 1. Signature And Help

*Lines 1–29*

```matlab
function claims = associate(pred, warped, direction, slice, nrm, nobs, ambiguous, cfg, searcher)
    %   This function lets each visible landmark claim the warped events
    %   that fit its predicted edge. Well-observed landmarks claim first
    %   and an event can only be claimed once. Each successful claim
    %   becomes one observation, built from the RAW event positions at
    %   their mean time.
    %
    %   Inputs:
    %       PRED -> Struct from prog.predict
    %       WARPED -> [E, 2], event positions warped to tc
    %       DIRECTION -> [E, 2], unit normal-flow direction of each event
    %       SLICE -> Struct with fields t, x, y [E, 1] and flow [E, 2]
    %       NRM -> [L, 2], latest image normal of each prediction row
    %       NOBS -> [L, 1], observation count of each prediction row
    %       AMBIGUOUS -> [L, 1], logical, from prog.find_ambiguous
    %       CFG -> Struct, full configuration
    %       SEARCHER -> Optional KDTreeSearcher over WARPED, built once
    %              per slice by the caller (default: built here)
    %
    %   Outputs:
    %       CLAIMS -> Struct with fields:
    %              rows    [C, 6], new observations [t, id, u, v, nx, ny]
    %              k       [C, 1], prediction row of each claim
    %              mature  [C, 1], logical, claim by an unambiguous landmark
    %              ratio   [P, 1], predicted/measured image speed of each
    %                      mature claim (diagnostic)
    %              used    [E, 1], logical, events claimed by any landmark
    %              found   [L, 1], logical, prediction rows that claimed

```

Predictions, warped events and their directions, the raw slice, the landmarks' normals and observation counts, the ambiguity flags, the configuration and an optional prebuilt search tree.

### 2. Empty Result Containers

*Lines 30–39*

```matlab
    L = numel(pred.ids);
    E = size(warped, 1);

    claims.rows   = zeros(0, 6);
    claims.k      = zeros(0, 1);
    claims.mature = false(0, 1);
    claims.ratio  = zeros(0, 1);
    claims.used   = false(E, 1);
    claims.found  = false(L, 1);

```

Claims start empty; `used` marks events per slice, `found` landmarks that claimed.

### 3. No Events

*Lines 40–44*

```matlab
    if E == 0
        return;
    end

    %-----%
```

Nothing to claim.

### 4. Neighbours

*Lines 45–52*

```matlab
    % Events within the tangent gate of each prediction (indices into the
    % slice), from the slice's search tree when the caller built one
    if nargin < 9 || isempty(searcher)
        neighbors = rangesearch(warped, pred.uv, cfg.prog.gate_tangent_px);
    else
        neighbors = rangesearch(searcher, pred.uv, cfg.prog.gate_tangent_px);
    end

```

A range search (on the caller's tree when given) lists, for every prediction, the warped events within the tangent gate.

### 5. All Gates At Once

*Lines 53–74*

```matlab
    % All four gates for every (landmark, event) pair at once: on the
    % edge line, near along it, moving the predicted way, and with a
    % compatible edge orientation. The offsets are split across and along
    % the EVENT's own edge direction. The sequential claim below only
    % consumes these pairs (2026-10-11; same claims as the per-landmark
    % loop it replaces)
    cnt = cellfun('length', neighbors);
    ki  = repelem((1:L)', cnt);
    ei  = horzcat(neighbors{:})';
    if ~isempty(ei)
        pe = warped(ei, :) - pred.uv(ki, :);
        d  = direction(ei, :);
        normal_error  = sum(pe .* d, 2);
        tangent_error = pe(:, 1) .* d(:, 2) - pe(:, 2) .* d(:, 1);
        ok = pred.inside(ki) & ...
             abs(normal_error) < cfg.prog.gate_normal_px & ...
             abs(tangent_error) < cfg.prog.gate_tangent_px & ...
             sum(d .* pred.flow(ki, :), 2) > 0 & ...
             abs(sum(d .* nrm(ki, :), 2)) > cfg.prog.min_normal_cos;
        ki = ki(ok);
        ei = ei(ok);
    end
```

The neighbour lists are flattened into (landmark, event) pairs. For each pair the offset from the prediction is split into a component along the event's flow direction (across the edge) and one perpendicular to it (along the edge); the four gates are evaluated for all pairs with vector operations, and only passing pairs are kept.

### 6. Per-Landmark Ranges

*Lines 75–78*

```matlab
    cnt_ok = accumarray(ki, 1, [L, 1]);
    stop   = cumsum(cnt_ok);
    start  = stop - cnt_ok + 1;

```

Passing pairs are grouped by landmark (they are already in landmark order), giving each landmark a contiguous range of candidate events.

### 7. Claim Order

*Lines 79–81*

```matlab
    % Well-observed landmarks claim first (stable sort keeps ties in order)
    [~, order] = sort(nobs, 'descend');

```

By observation count, descending.

### 8. Preallocated Outputs

*Lines 82–86*

```matlab
    rows_out   = zeros(L, 6);
    k_out      = zeros(L, 1);
    mature_out = false(L, 1);
    ratio_out  = nan(L, 1);
    n_out      = 0;
```

One potential claim per landmark.

### 9. The Greedy Claim Loop

*Lines 87–91*

```matlab
    for k = order'
        if ~pred.inside(k) || cnt_ok(k) < cfg.prog.min_claim_events
            continue;
        end

```

Invisible landmarks and those with too few passing events are skipped at once.

### 10. Remove Events Already Claimed

*Lines 92–98*

```matlab
        % Fitting events nobody has claimed yet
        c = ei(start(k):stop(k));
        c = c(~claims.used(c));
        if numel(c) < cfg.prog.min_claim_events
            continue;
        end

```

Of the landmark's passing events, those an earlier landmark took are removed; fewer than `min_claim_events` left means no claim.

### 11. Mark Them Used

*Lines 99–101*

```matlab
        % Claim the events
        claims.used(c) = true;

```

These events belong to this landmark for this slice.

### 12. The Observation

*Lines 102–110*

```matlab
        % One observation from the RAW positions at their mean time, with
        % the mean normal-flow direction as the edge normal
        n_mean = geom.unit_rows(mean(slice.flow(c, :), 1));
        n_out  = n_out + 1;
        rows_out(n_out, :) = [mean(slice.t(c)), pred.ids(k), ...
                              mean(slice.x(c)), mean(slice.y(c)), n_mean];
        k_out(n_out)      = k;
        mature_out(n_out) = ~ambiguous(k);

```

Mean time, the landmark id, the mean raw position and the mean flow direction as the normal; whether the claim is mature (the landmark was not ambiguous).

### 13. Speed Ratio

*Lines 111–118*

```matlab
        % Diagnostic: predicted speed along the edge normal over measured
        % speed (1 means the motion model matches the events)
        if mature_out(n_out)
            ratio_out(n_out) = mean(direction(c, :) * pred.flow(k, :)') / ...
                               mean(vecnorm(slice.flow(c, :), 2, 2));
        end
    end

```

For mature claims, the predicted image speed along the edge normal divided by the measured event speed: 1 when the motion model matches the events.

### 14. Trim The Outputs

*Lines 119–124*

```matlab
    claims.rows   = rows_out(1:n_out, :);
    claims.k      = k_out(1:n_out);
    claims.mature = mature_out(1:n_out);
    claims.ratio  = ratio_out(mature_out(1:n_out));
    %-----%

```

Only the claims made.

### 15. Which Landmarks Claimed

*Lines 125–127*

```matlab
    claims.found(claims.k) = true;

end
```

From the claim rows.

## Parameters It Reads

From [[config|config]], with the value there and its description:

| parameter | default | meaning |
| --- | --- | --- |
| `cfg.prog.gate_normal_px` | `GATE_PX` | – |
| `cfg.prog.gate_tangent_px` | `cfg.surface.cell_px` | DERIVED: an edge fragment is one surface cell long |
| `cfg.prog.min_claim_events` | `MIN_EVENTS` | – |
| `cfg.prog.min_normal_cos` | `0.5` | FIXED: edge orientation within 60 deg |
## Calls

- [[geom.unit_rows|geom-unit_rows]]
## Called By

- [[prog.step|prog-step]]

---
*Generated by `documentation/_tools/make_docs.py` from `+prog/associate.m` and `documentation/_src/prog-associate.txt`.*
