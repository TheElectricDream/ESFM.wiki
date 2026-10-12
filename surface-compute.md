# surface.compute

*File `+surface/compute.m` · 143 lines · package `+surface`*

| 🔬 **Novel In This Pipeline** |
| --- |
| Overlapping plane-fit grids with best-of selection. The classic plane fit uses one fixed grid of cells, so an edge that straddles a cell border is fitted badly or rejected. Here the same cell size is fitted on grids shifted by `stride_px` in x and y (and by half a window in time), and each event keeps the most planar valid estimate among all the cells that contain it. Flow vectors are never averaged across grids; an event takes exactly one cell's answer. This recovers events a single grid rejects and sharpens the flow at cell borders. |

## What It Does

The front end of the pipeline. For every event it decides whether the event belongs to a clean, moving edge (`accept`) and, if so, how fast that edge moves across itself in the image (`flow`, the normal flow in pixels per second). It does this by fitting planes to small space-time boxes of events with [[surface.fit_cells|surface-fit_cells]], on several overlapping grids, and keeping for each event the best fit among the boxes that contain it. Roughly a third of the raw events survive; the rest (flicker, noise, blobs) never reach the rest of the pipeline.

## Line By Line

Every line of the file, in order. The code is quoted from the file itself.

### 1. Signature And Help

*Lines 1–23*

```matlab
function [accept, flow] = compute(ev, scfg, time_range)
    
    %   Takes the per-cell plane fitting code and wraps it into the
    %   pipeline. Spatial cells retain their cell_px width but overlap at
    %   stride_px spacing in both image axes. Each shifted grid is fitted
    %   separately, and each event keeps the most planar valid estimate
    %   from its containing cells. With two_offset_grids, we also fit a
    %   half-window-shifted temporal grid. When
    %   polarity is included, it is treated as two different planes. Then
    %   we have a series of criteria to filter out events and return the
    %   normal-flow estimation.
    %
    %   Inputs: 
    %       EV -> Struct, contains event stream
    %       SCFG -> Struct, contains parameters for surface estimation
    %           stride_px must divide cell_px and lie in (0, cell_px].
    %           Missing stride_px, or stride_px = cell_px, preserves the
    %           original one/two-grid behavior.
    %
    %   Outputs:
    %       ACCEPT -> [N, 1], true if event is on a clean moving plane
    %       FLOW -> [N, 2], normal flow in pixels/s and zero otherwise

```

Events in, an accept mask and a flow vector per event out. The help block explains the overlapping grids and the time-window arguments.

### 2. Outputs Start Empty

*Lines 24–32*

```matlab
    % Count up the total number of events being analysed in this pass
    N = numel(ev.t);

    % Then we can predefine some variables for storage -- we will define
    % "accept" as events that have acceptable flow and "flow" to be the
    % velocity of each kernel
    accept = false(N, 1);
    flow   = zeros(N, 2);

```

`N` events; nothing accepted and zero flow until a cell says otherwise.

### 3. Target Versus Support Events

*Lines 33–39*

```matlab
    % Separate the events we want results FOR from events needed to FIT
    % their cells. One cell duration on either side covers the relevant
    % temporal cells of both the unshifted and half-cell-shifted grids.
    % Keep the original timestamps: changing their origin changes the grid.
    target = true(N, 1);
    support = true(N, 1);

```

Results are only wanted for events inside the requested time window, but the cells at the window's ends need the events just outside it to be fitted properly. `target` marks events to report; `support` marks the events used for fitting (the window widened by one cell duration on each side).

### 4. Validate The Window

*Lines 40–53*

```matlab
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

When a time range is given its shape and order are checked, and the two masks are computed from the event times. The original timestamps are kept because shifting them would move the grid.

### 5. Early Exit

*Lines 54–58*

```matlab
    % Nothing requested: leave the full-length outputs false/zero.
    if ~any(target)
        return;
    end

```

No target events: return the all-false, all-zero outputs.

### 6. Fit ON And OFF Separately

*Lines 59–66*

```matlab
    % Start by grouping events according to their polarity -- this way we
    % can do plane fitting using split polarity which is more robust
    if scfg.split_polarities
        groups = {ev.p > 0, ev.p <= 0};
    else 
        groups = {true(N, 1)};
    end

```

An edge produces ON events on one side and OFF events on the other; fitting them separately gives two cleaner planes than one mixed cloud. `groups` is a list of masks, one per polarity (or one for all events when the option is off).

### 7. The Stride

*Lines 67–79*

```matlab
    % Missing stride preserves callers using the original configuration.
    stride_px = scfg.cell_px;
    if isfield(scfg, 'stride_px')
        stride_px = scfg.stride_px;
    end
    validateattributes(scfg.cell_px, {'numeric'}, ...
        {'scalar', 'real', 'finite', 'positive'});
    validateattributes(stride_px, {'numeric'}, ...
        {'scalar', 'real', 'finite', 'positive', '<=', scfg.cell_px});
    phases = scfg.cell_px / stride_px;
    assert(abs(phases - round(phases)) <= 32 * eps(phases), ...
        'surface:InvalidStride', 'stride_px must divide cell_px exactly.');

```

Older callers without `stride_px` get the original behaviour (stride = cell width, no overlap). Both numbers are validated; the stride must divide the cell width exactly, so the shifted grids line up on a lattice.

### 8. Temporal Offsets

*Lines 80–86*

```matlab
    % Retain the original grid offsets when spatial overlap is disabled.
    offsets = [0 0 0];
    if scfg.two_offset_grids
        offsets = [offsets; scfg.cell_px / 2, scfg.cell_px / 2,...
            scfg.cell_s / 2];
    end

```

The base grid has offset zero. With `two_offset_grids` a second grid shifted by half a cell in x, y and time is added, as in the original method.

### 9. The Lattice Of Spatial Offsets

*Lines 87–95*

```matlab
    if round(phases) > 1
        % Interleaved full-size grids form a lattice of overlapping cells.
        % Take every x/y combination; diagonal shifts alone leave gaps.
        spatial_offsets = (0:round(phases)-1) * stride_px;
        temporal_offsets = offsets(:, 3);
        [ox, oy, ot] = ndgrid(spatial_offsets, spatial_offsets, temporal_offsets);
        offsets = [ox(:), oy(:), ot(:)];
    end

```

With overlap (cell width / stride > 1), every combination of x shift and y shift at multiples of the stride is used, each with every temporal offset; `ndgrid` enumerates them. Diagonal shifts alone would leave uncovered corners, as the comment notes.

### 10. Loop Over Polarities

*Lines 96–104*

```matlab
    % Start looking through all of the polarity groups
    for g = 1:numel(groups)
        idx = find(groups{g} & support);

        % If there is nothing in a group then skip
        if isempty(idx)
            continue;
        end

```

`idx` are the support events of this polarity; an empty group is skipped.

### 11. Best-So-Far Per Event

*Lines 105–110*

```matlab
        % Rank all containing cells, requiring each candidate to pass the
        % original geometric and per-event warped-support checks.
        best_ok = false(numel(idx), 1);
        best_planarity = inf(numel(idx), 1);
        best_vel = zeros(numel(idx), 2);

```

For each event: whether any cell has accepted it, the planarity of the best cell so far (lower is flatter, start at infinity) and that cell's velocity.

### 12. Loop Over Grids

*Lines 111–113*

```matlab
        % Start the for-loop and loop over all offset cases
        for offset_case = 1:size(offsets, 1)

```

Each offset is one full grid.

### 13. Fit This Grid

*Lines 114–117*

```matlab
            % Calculate the surface velocities
            f = surface.fit_cells(ev.t(idx), ev.x(idx), ev.y(idx), scfg, ...
                offsets(offset_case, :), true);

```

[[surface.fit_cells|surface-fit_cells]] fits every cell of this grid and returns, per event, the fit quality and velocity of the cell the event fell into.

### 14. The Three Acceptance Tests

*Lines 118–124*

```matlab
            % Calculate if a grid is acceptable -- these are basically more
            % criteria that are added to indicate good flow, so looking for
            % a thin sheet relative to width, and strong indication that
            % warped events are piling up
            ok = f.ok & f.planarity <= scfg.max_planarity_ratio & ...
                f.support >= scfg.min_warped_support;

```

A cell's events are accepted when the cell had enough events with a time-tilted plane (`f.ok`), the plane is thin enough relative to its width (`planarity`), and enough events pile onto the same pixel after motion compensation with the fitted velocity (`support`): the fitted velocity really sharpens the edge.

### 15. Is This Cell Better?

*Lines 125–127*

```matlab
            % Check that the current planarity values is the best set
            better = ok & (f.planarity < best_planarity);

```

Better means accepted and flatter than the best so far.

### 16. Keep The Better Fit

*Lines 128–134*

```matlab
            % Populate the arrays
            best_ok(better)         = true;
            best_planarity(better)  = f.planarity(better);
            best_vel(better, :)     = f.vel(better, :);

        end

```

Those events take this cell's planarity and velocity.

### 17. Write Only The Target Events

*Lines 135–143*

```matlab
        % Fit using all supporting events, but publish only requested ones.
        % Write to original event indices so output still aligns with ev.
        report = target(idx);
        accept(idx(report))  = best_ok(report);
        flow(idx(report), :) = best_vel(report, :);
    
    end

end
```

Only target events are written back, at their original indices so the outputs line up with `ev`; support-only events outside the window stay unreported.

## Parameters It Reads

From [[config|config]], with the value there and its description:

| parameter | default | meaning |
| --- | --- | --- |
| `cfg.surface.cell_px` | `8` | FIXED: spatial cell [px]; 6 and 10 mildly worse |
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
*Generated by `documentation/_tools/make_docs.py` from `+surface/compute.m` and `documentation/_src/surface-compute.txt`.*
