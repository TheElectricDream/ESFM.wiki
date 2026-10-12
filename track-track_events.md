# track.track_events

*File `+track/track_events.m` · 210 lines · package `+track`*

| 🔬 **Novel In This Pipeline** |
| --- |
| Normal flow as a velocity measurement, and a signed direction gate. In an ablation against motion capture (2026-10-09) these two ingredients took the share of tracks that stay on one rigid edge from 47–57 % to 76–82 %: the events' own normal flow updates the track's velocity across the edge directly (a centroid alone cannot see motion within one slice), and an event is only claimed if its flow direction agrees in sign with the track's edge normal (within 20°), which stops a track from jumping to a neighbouring edge moving the other way. The dormant/resume mechanism bridges short gaps without inventing positions. |

## What It Does

Turns accepted events with normal flow into 2-D tracks of edge fragments. Events are cut into short time slices (0.1 s) and moved to the slice centre with their normal flow, so each slice shows sharp edges. Each track predicts where its fragment is, claims the warped events in a small disc around the prediction that move its way, and updates a Kalman filter on position and velocity with two measurements: the centroid of the claimed events, and their mean normal flow as the velocity across the edge. Unclaimed events seed new tracks; a track that goes quiet can be resumed by a seed that appears where it was heading.

## The Idea In Equations

Per track the state is (x, y, vx, vy) with constant velocity over one slice and acceleration noise q. The measurement is three numbers: the centroid offset in x and y, and the normal-flow speed projected on the edge normal n, i.e. `z = [cx; cy; n·v]`. Standard Kalman predict/update equations follow, with a velocity noise that grows with the measured speed.

## Line By Line

Every line of the file, in order. The code is quoted from the file itself.

### 1. Signature And Help

*Lines 1–32*

```matlab
%-----%
function [tracks, slice_times] = track_events(t, x, y, flow, slice_dt, tcfg)
    %   This function turns a stream of accepted events into 2D feature
    %   tracks. Events are grouped into short time slices and warped to
    %   the slice centre with their normal flow, so every slice shows
    %   sharp edges. Each live track predicts where its edge fragment is,
    %   claims the warped events inside a small disc that also move the
    %   way the track moves, and updates a Kalman filter on position and
    %   velocity. The claimed events give two measurements: their centroid
    %   (position) and their mean normal flow (velocity across the edge).
    %   Unclaimed events seed new tracks; a track lost for a short while
    %   can be resumed by a seed that appears where it was heading.
    %
    %   Inputs:
    %       T -> [N, 1], timestamps of accepted events [s]
    %       X -> [N, 1], x-location of accepted events [px]
    %       Y -> [N, 1], y-location of accepted events [px]
    %       FLOW -> [N, 2], normal flow of accepted events [px/s]
    %       SLICE_DT -> Scalar, duration of a time slice [s]
    %       TCFG -> Struct, tracker parameters (cfg.track)
    %
    %   Outputs:
    %       TRACKS -> {1, K} cell, history of every track longer than
    %              tcfg.min_length; each history is [M, 5] with rows
    %              [time, x, y, normal_x, normal_y]
    %       SLICE_TIMES -> [F, 1], centre time of every slice [s]
    %
    %   Replaces the alpha-beta tracker of the same name (kept in
    %   _removed_2026-10-10). The two ingredients that matter, found by
    %   ablation against motion capture: the direction gate, and the normal
    %   flow of the claimed events used as a velocity measurement.

```

Events of a window (time, position, flow), the slice length and the tracker settings. Returns one history per track and the slice centre times. The help block records the ablation this tracker came from.

### 2. Sort And Slice

*Lines 33–42*

```matlab
    % Sort the events in time and define the slices
    [t, order] = sort(t);
    x    = x(order);
    y    = y(order);
    flow = flow(order, :);

    edges       = t(1) : slice_dt : t(end) + slice_dt;
    slice_times = edges(1:end-1).' + slice_dt / 2;
    bounds      = [track.find_slice_starts(t, edges), numel(t) + 1];

```

Events are sorted by time; slice edges run from the first event to just past the last in steps of the slice length; the centre times are the midpoints; `bounds` holds the first event index of every slice (see [[track.find_slice_starts|track-find_slice_starts]]).

### 3. Kalman Matrices

*Lines 43–49*

```matlab
    % Kalman model: constant velocity over one slice, with an acceleration
    % noise of tcfg.q_acc
    F = [1 0 slice_dt 0; 0 1 0 slice_dt; 0 0 1 0; 0 0 0 1];
    q = tcfg.q_acc^2;
    d = slice_dt;
    Q = q * [d^4/4 0 d^3/2 0; 0 d^4/4 0 d^3/2; d^3/2 0 d^2 0; 0 d^3/2 0 d^2];

```

`F` moves position by velocity × slice length; `Q` is the process noise of a constant-velocity model driven by acceleration noise q (the standard discrete white-noise acceleration form).

### 4. Track Containers

*Lines 50–54*

```matlab
    blank   = struct('p', [], 'v', [], 'P', [], 'n', [], 't', [], 'hist', [], 'miss', 0);
    live    = blank([]);
    done    = blank([]);
    dormant = blank([]);

```

A template track struct and three empty struct arrays: live tracks, finished tracks, and dormant tracks (lost recently, may be resumed).

### 5. Loop Over Slices

*Lines 55–62*

```matlab
    for k = 1:numel(edges) - 1
        lo = bounds(k);
        hi = bounds(k+1) - 1;
        tc = slice_times(k);
        if hi < lo
            continue;
        end

```

Each slice is processed in turn; an empty slice is skipped.

### 6. Warp The Slice

*Lines 63–71*

```matlab
        % Events of this slice, warped to the slice centre
        eX = x(lo:hi);
        eY = y(lo:hi);
        eF = flow(lo:hi, :);
        eT = t(lo:hi);
        W  = [eX - eF(:,1) .* (eT - tc), eY - eF(:,2) .* (eT - tc)];
        D  = geom.unit_rows(eF);
        used = false(numel(eX), 1);

```

Each event moves along its normal flow by the time difference to the slice centre, so the slice's events line up on sharp edges. `D` is the unit flow direction per event; `used` marks events claimed by a track.

### 7. Order And Predict

*Lines 72–86*

```matlab
        % Predict and update the live tracks, longest first
        if ~isempty(live)
            ages = arrayfun(@(s) size(s.hist, 1), live);
            [~, order] = sort(ages, 'descend');

            pred = zeros(numel(live), 2);
            for i = 1:numel(live)
                st = F * [live(i).p(:); live(i).v(:)];
                live(i).p = st(1:2)';
                live(i).v = st(3:4)';
                live(i).P = F * live(i).P * F' + Q;
                live(i).t = tc;
                pred(i, :) = st(1:2)';
            end

```

Longer tracks claim first (they are more trustworthy). Every live track is advanced one slice with `F` and its covariance grown by `Q`.

### 8. Candidate Events

*Lines 87–88*

```matlab
            nbs = rangesearch(W, pred, tcfg.disc_px);
            for i = order
```

A range search finds, for every prediction, the warped events within the claim disc (3 px). The loop then visits tracks in the chosen order.

### 9. Unclaimed Neighbours

*Lines 89–95*

```matlab
                nb = nbs{i}(:);
                nb = nb(~used(nb));
                if numel(nb) < tcfg.min_events
                    live(i).miss = live(i).miss + 1;
                    continue;
                end

```

Events already claimed by an earlier track are removed; with fewer than `min_events` left the track records a miss.

### 10. The Direction Gate

*Lines 96–102*

```matlab
                % Own events: inside the disc and moving the track's way
                n   = live(i).n;
                own = D(nb, :) * n' > tcfg.cos_edge;
                if nnz(own) < tcfg.min_events
                    live(i).miss = live(i).miss + 1;
                    continue;
                end
```

Of the neighbours, only those whose flow direction agrees in sign with the track's edge normal (cosine above `cos_edge`) belong to this track; again a miss if too few remain.

### 11. The Measurement

*Lines 103–106*

```matlab
                io     = nb(own);
                n_meas = geom.unit_rows(mean(D(io, :), 1));
                pe     = W(io, :) - pred(i, :);

```

From the claimed events: their mean flow direction as the new edge normal, the offsets of their warped positions from the prediction.

### 12. Measurement Vector And Noise

*Lines 107–114*

```matlab
                % Measurements: the centroid offset (both directions) and
                % the normal flow as the velocity across the edge
                zv    = mean(eF(io, :) * n_meas');
                sig_v = max(tcfg.sigma_v_floor, tcfg.sigma_v_rel * abs(zv));
                H  = [1 0 0 0; 0 1 0 0; 0 0 n_meas];
                R  = diag([tcfg.sigma_n^2, tcfg.sigma_n^2, sig_v^2]);
                zz = [mean(pe, 1)'; zv - live(i).v * n_meas'];

```

`zv` is the mean normal-flow speed along the new normal. The measurement matrix `H` reads the two position states directly and projects the velocity on the normal; the velocity noise is a floor plus a fraction of the measured speed. `zz` is the innovation: centroid offset, and measured minus predicted normal speed.

### 13. Kalman Update

*Lines 115–121*

```matlab
                Pp = live(i).P;
                S  = H * Pp * H' + R;
                K  = Pp * H' / S;
                st = [pred(i, :)'; live(i).v(:)] + K * zz;
                Pp = (eye(4) - K * H) * Pp;
                Pp = (Pp + Pp') / 2;

```

Innovation covariance, Kalman gain, state update, covariance update, and a symmetrisation against rounding.

### 14. Store The Update

*Lines 122–131*

```matlab
                used(io)  = true;
                live(i).p = st(1:2)';
                live(i).v = st(3:4)';
                live(i).P = Pp;
                live(i).n = n_meas;
                live(i).t = tc;
                live(i).hist(end+1, :) = [tc, st(1:2)', n_meas];
                live(i).miss = 0;
            end

```

The events are marked used; the track takes its new position, velocity, covariance and normal, appends `[time, x, y, normal]` to its history and resets its miss counter.

### 15. Retire Or Keep Dormant

*Lines 132–148*

```matlab
            % Retire tracks unseen for too long; long ones stay dormant for
            % a while so a compatible seed can resume them
            retire = [live.miss] > tcfg.max_miss;
            if any(retire)
                r    = live(retire);
                long = arrayfun(@(s) size(s.hist, 1), r) >= tcfg.min_length;
                done    = [done, r(~long)];    %#ok<AGROW>
                dormant = [dormant, r(long)];  %#ok<AGROW>
                live    = live(~retire);
            end
            if ~isempty(dormant)
                expired = [dormant.t] < tc - tcfg.dormant_s - tcfg.max_miss * slice_dt;
                done    = [done, dormant(expired)]; %#ok<AGROW>
                dormant = dormant(~expired);
            end
        end

```

Tracks that missed more slices than allowed leave the live set: short ones are finished, long ones become dormant so a later seed can resume them. Dormant tracks that have waited too long are finished too.

### 16. Seeds From Unclaimed Events

*Lines 149–155*

```matlab
        % Seed new tracks from the unclaimed events, one per grid cell
        % whose events share one flow direction
        un = find(~used);
        if ~isempty(un)
            key = floor(W(un, 2) / tcfg.seed_cell_px) * 10000 + floor(W(un, 1) / tcfg.seed_cell_px);
            [~, ~, inv] = unique(key);
            cnt = accumarray(inv, 1);
```

Unclaimed warped events are binned into grid cells (the key packs the cell row and column into one number).

### 17. One Seed Per Coherent Cell

*Lines 156–170*

```matlab
            for c = find(cnt >= tcfg.min_events)'
                ids  = un(inv == c);
                mdir = mean(D(ids, :), 1);
                coh  = norm(mdir);
                if coh < tcfg.min_coherence
                    continue;
                end
                n  = mdir / coh;
                tg = [-n(2), n(1)];
                p0 = mean(W(ids, :), 1);
                v0 = mean(eF(ids, :), 1);
                Rnt  = [n; tg];
                Ppos = Rnt' * diag([tcfg.sigma_n^2, tcfg.seed_sigma_t^2]) * Rnt;
                P0   = blkdiag(Ppos, tcfg.seed_sigma_v^2 * eye(2));

```

A cell with enough events whose flow directions agree (mean resultant length above `min_coherence`) becomes a seed: position at the events' centroid, velocity their mean flow, and a starting covariance that is tight across the edge and loose along it and in velocity (built in the normal/tangent frame `Rnt`).

### 18. Resume Or Start

*Lines 171–203*

```matlab
                % Resume a dormant track that predicts here with the same
                % edge, otherwise start a new one
                resumed = false;
                if ~isempty(dormant)
                    dp  = reshape([dormant.p], 2, [])';
                    dv  = reshape([dormant.v], 2, [])';
                    dn  = reshape([dormant.n], 2, [])';
                    dtd = tc - [dormant.t]';
                    pp  = dp + dv .* dtd;
                    ok  = vecnorm(pp - p0, 2, 2) < tcfg.dormant_gate_px & dn * n' > tcfg.dormant_cos;
                    if any(ok)
                        j = find(ok);
                        [~, jj] = min(vecnorm(pp(j, :) - p0, 2, 2));
                        j = j(jj);
                        s = dormant(j);
                        dormant(j) = [];
                        s.p = p0; s.v = v0; s.P = P0; s.n = n; s.t = tc; s.miss = 0;
                        s.hist(end+1, :) = [tc, p0, n];
                        live(end+1) = s; %#ok<AGROW>
                        resumed = true;
                    end
                end
                if ~resumed
                    s = blank;
                    s.p = p0; s.v = v0; s.P = P0; s.n = n; s.t = tc; s.miss = 0;
                    s.hist = [tc, p0, n];
                    live(end+1) = s; %#ok<AGROW>
                end
                used(ids) = true;
            end
        end
    end

```

Every dormant track is extrapolated to now; if one predicts within the resume gate with a compatible normal, the closest resumes with the seed's state and its history continues. Otherwise a new track starts. The seed's events are marked used.

### 19. Collect The Tracks

*Lines 204–210*

```matlab
    % Every track that lasted long enough, whatever state it ended in
    done   = [done, dormant, live];
    lens   = arrayfun(@(s) size(s.hist, 1), done);
    done   = done(lens >= tcfg.min_length);
    tracks = {done.hist};
end
%-----%
```

At the end every track, whatever state it was in, is kept if its history is at least `min_length` samples; the histories are returned as a cell array.

## Parameters It Reads

From [[config|config]], with the value there and its description:

| parameter | default | meaning |
| --- | --- | --- |
| `cfg.track.cos_edge` | `cosd(20)` | FIXED: claimed events move within 20 deg of the track's normal (signed); 35 worse |
| `cfg.track.disc_px` | `GATE_PX` | events a track may claim: within this disc of the prediction |
| `cfg.track.dormant_cos` | `cosd(25)` | FIXED: normal agreement for resuming a lost track |
| `cfg.track.dormant_gate_px` | `8` | FIXED: position gate for resuming a lost track [px] |
| `cfg.track.dormant_s` | `3.0` | FIXED: a lost track can be resumed for this long [s] |
| `cfg.track.max_miss` | `round(MAX_GAP_S / cfg.data.slice_s)` | DERIVED: slices in MAX_GAP_S |
| `cfg.track.min_coherence` | `0.7` | FIXED: a seed cell needs one flow direction (mean resultant length) |
| `cfg.track.min_events` | `MIN_EVENTS` | – |
| `cfg.track.min_length` | `MIN_OBS` | – |
| `cfg.track.q_acc` | `40` | FIXED: process noise, image acceleration [px/s^2] |
| `cfg.track.seed_cell_px` | `2 * GATE_PX` | DERIVED: seed cells span one gate diameter (6 px) |
| `cfg.track.seed_sigma_t` | `3.0` | FIXED: along-edge position uncertainty of a seed [px] |
| `cfg.track.seed_sigma_v` | `3.0` | FIXED: velocity uncertainty of a seed [px/s] |
| `cfg.track.sigma_n` | `1.0` | FIXED: centroid measurement noise [px] |
| `cfg.track.sigma_v_floor` | `1.0` | FIXED: normal-flow velocity measurement noise, floor [px/s] |
| `cfg.track.sigma_v_rel` | `0.3` | FIXED: ... relative part |
## Calls

- [[geom.unit_rows|geom-unit_rows]]
- [[track.find_slice_starts|track-find_slice_starts]]
## Called By

- [[main|main]]
- [[track.track_chunks|track-track_chunks]]

---
*Generated by `documentation/_tools/make_docs.py` from `+track/track_events.m` and `documentation/_src/track-track_events.txt`.*
