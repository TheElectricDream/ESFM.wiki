# surface.compute_baseline

*File `+surface/compute_baseline.m` · 68 lines · package `+surface`*

| ℹ️ **Standard Technique** |
| --- |
| The single-grid plane fit this baseline implements is the standard event-camera normal-flow method; the pipeline's version is [[surface.compute|surface-compute]]. |

## What It Does

The reference version of the front end: one unshifted grid, no motion-compensated support test, no choice between grids. It keeps the same polarity split, normalised plane fit and thresholds as [[surface.compute|surface-compute]], so the regression test `tests/test_surface_overlap.m` can show what the overlapping grids add. The pipeline itself does not call it.

## Line By Line

Every line of the file, in order. The code is quoted from the file itself.

### 1. Signature And Help

*Lines 1–18*

```matlab
function [accept, flow] = compute_baseline(ev, scfg, time_range)
    %COMPUTE_BASELINE Single-grid PCA baseline for surface.compute.
    %
    %   [accept, flow] = surface.compute_baseline(ev, scfg)
    %   [accept, flow] = surface.compute_baseline(ev, scfg, time_range)
    %
    %   Fits only the unshifted grid, skips motion-compensated support,
    %   and performs no selection between grids. Keeps the same polarity
    %   grouping, normalized covariance fit, normal-flow conversion, and
    %   event-count, time-normal, and planarity thresholds as compute.
    %   scfg.stride_px, scfg.two_offset_grids, and
    %   scfg.min_warped_support are unused.
    %
    %   time_range is [start_s end_s), using the original timestamps.
    %   Supporting events outside that range complete the fitted cells.
    %   Outputs retain the full input length and original event ordering;
    %   rejected or unrequested events have accept=false and flow=[0 0].

```

Same interface as [[surface.compute|surface-compute]]; the help block lists which settings it ignores.

### 2. Outputs Start Empty

*Lines 19–22*

```matlab
    N = numel(ev.t);
    accept = false(N, 1);
    flow = zeros(N, 2);

```

All events rejected, zero flow.

### 3. Target And Support Masks

*Lines 23–40*

```matlab
    % Keep the same target/support window semantics as surface.compute.
    target = true(N, 1);
    support = true(N, 1);

    if nargin >= 3 && ~isempty(time_range)
        validateattributes(time_range, {'numeric'}, ...
            {'vector', 'numel', 2, 'real', 'finite'});
        validateattributes(scfg.cell_s, {'numeric'}, ...
            {'scalar', 'real', 'finite', 'positive'});
        assert(time_range(2) > time_range(1), ...
            'time_range must satisfy end_s > start_s.');

        eventTime = ev.t(:);
        target = eventTime >= time_range(1) & eventTime < time_range(2);
        support = eventTime >= time_range(1) - scfg.cell_s & ...
                  eventTime <  time_range(2) + scfg.cell_s;
    end

```

Identical to the main function: results for events in the window, fits using events one cell duration beyond it.

### 4. Early Exit

*Lines 41–44*

```matlab
    if ~any(target)
        return;
    end

```

Nothing requested.

### 5. Polarity Groups

*Lines 45–50*

```matlab
    if scfg.split_polarities
        groups = {ev.p > 0, ev.p <= 0};
    else
        groups = {true(N, 1)};
    end

```

ON and OFF events fitted separately, as in the main function.

### 6. One Grid Per Polarity

*Lines 51–60*

```matlab
    for g = 1:numel(groups)
        idx = find(groups{g} & support);
        if isempty(idx)
            continue;
        end

        % One plane per unshifted cell, with no warping/support work.
        f = surface.fit_cells(ev.t(idx), ev.x(idx), ev.y(idx), ...
            scfg, [0 0 0], false);

```

The support events of the polarity are fitted on the unshifted grid only, with the support computation switched off (`false`).

### 7. Geometric Tests Only

*Lines 61–63*

```matlab
        % Geometric validity only: no support gate or best-grid ranking.
        ok = f.ok & f.planarity <= scfg.max_planarity_ratio;

```

Enough events, a time-tilted normal and a thin plane; no warped-support test, no comparison between grids.

### 8. Write The Accepted Events

*Lines 64–68*

```matlab
        report = target(idx) & ok;
        accept(idx(report)) = true;
        flow(idx(report), :) = f.vel(report, :);
    end
end
```

Target events that passed take their cell's velocity.

## Parameters It Reads

From [[config|config]], with the value there and its description:

| parameter | default | meaning |
| --- | --- | --- |
| `cfg.surface.cell_s` | `0.8` | temporal window of a surface cell [s]; scale as 1/(image speed) |
| `cfg.surface.max_planarity_ratio` | `0.45` | FIXED: thin-sheet test in normalized space; 0.35 and 0.55 both worse |
| `cfg.surface.min_warped_support` | `MIN_EVENTS` | FIXED: REQUIRED (removing it degrades the cloud) |
| `cfg.surface.split_polarities` | `true` | FIXED: structural choice |
| `cfg.surface.stride_px` | `4` | EXPERIMENT: spacing of overlapping cells [px]; use cell_px for the original grids |
| `cfg.surface.two_offset_grids` | `true` | use a second half-window temporal grid (original diagonal shift when stride_px = cell_px) |
## Calls

- [[surface.fit_cells|surface-fit_cells]]
## Called By

- [[main|main]]

---
*Generated by `documentation/_tools/make_docs.py` from `+surface/compute_baseline.m` and `documentation/_src/surface-compute_baseline.txt`.*
