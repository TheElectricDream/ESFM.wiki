# track.build_observations

*File `+track/build_observations.m` · 86 lines · package `+track`*

| ℹ️ **Standard Technique** |
| --- |
| This function implements a known method or plain bookkeeping; the novelty of the pipeline lies elsewhere. |

## What It Does

Rearranges the tracks into a time-aligned table: one slice per row, one track per column, with the pixel position and edge normal where the track was seen and NaN elsewhere. Tracks with fewer than two samples are dropped. This makes "which tracks were visible at slice k, and where" a plain array lookup.

## Line By Line

Every line of the file, in order. The code is quoted from the file itself.

### 1. Signature And Help

*Lines 1–20*

```matlab
function [obs, track_ids] = build_observations(tracks, slice_times)
    %   This function is used to organize the track observations into a
    %   common time frame. Any given track is not guarenteed to
    %   start at the same time, and when we reconstruct the point cloud it
    %   is desirable to query the dataset and ask 'at X [seconds], which
    %   tracks are visible and what observation on said track occurs at
    %   that time step'. Tracks that have fewer than two samples are
    %   rejected. (Hot pixels never reach this point: the surface stage
    %   rejects cells whose events do not move.)
    %
    %   Inputs:
    %       TRACKS -> {1, K} cell, track histories from track.track_events
    %       SLICE_TIMES -> [F, 1], reference times used by tracking
    %
    %   Outputs:
    %       OBS -> [F, N, 4], observations (u, v, normal_x, normal_y), NaN where
    %              track N was not observed in frame F
    %       TRACK_IDS -> [N, 1], map to indicate where each observation is in
    %              the tracks structure

```

Track histories and the slice centre times in; the F×N×4 table and the ids of the kept tracks out.

### 2. Column Of Times

*Lines 21–24*

```matlab
    % Start by converting the time vector into a column (more of a 'just in
    % case')
    slice_times = slice_times(:);

```

Defensive reshaping.

### 3. Sizes

*Lines 25–28*

```matlab
    % Handle any preamble
    numSlices = numel(slice_times);
    numTracks = numel(tracks);

```

Number of slices and tracks.

### 4. All Missing To Start

*Lines 29–35*

```matlab
    % Count up the shared time steps and input tracks -- initially every
    % measurement is missing and so we set it to NaN
    obs     = nan(numSlices, numTracks, 4);

    % Initialize the array used to track which 'tracks' pass the filtering
    keep    = false(numTracks, 1);

```

The table starts as NaN everywhere; `keep` records which tracks pass.

### 5. Time Tolerance

*Lines 36–46*

```matlab
    % We should define a tolerance for matching time stamps -- this is
    % critical for event cameras since the resolution is so high
    timeScale       = max(1, max(abs(slice_times)));
    timeTolerance   = 32 * eps(timeScale);
    
    % Keep only the tolerance that is small enough that adjacent slice
    % times cannot both match the same sample
    if numSlices > 1
        timeTolerance = min(timeTolerance, min(diff(slice_times)) / 4);
    end

```

Track samples carry the slice centre time, which must match a slice time exactly up to rounding; the tolerance is a few units of floating-point spacing, and never more than a quarter of the slice spacing so two slices cannot both match one sample.

### 6. Loop Over Tracks

*Lines 47–56*

```matlab
    % Now we process the tracks
    for k = 1:numTracks
        
        h = tracks{k};  % [time, x, y, normal_x, normal_y]
        
        % Check if the history is empty
        if isempty(h)
            continue;  % skip
        end

```

Each history is a list of `[time, x, y, nx, ny]` rows.

### 7. Which Slice Each Sample Belongs To

*Lines 57–67*

```matlab
        % Match the timestamps to the slice indices -- for each sample
        % timestamp, 'matches' tells us if the corresponding time slice
        % exists and 'frame_idx' tells us the index in 'slice_times'
        [matched, frame_idx] = ismembertol(h(:, 1), slice_times,...
            timeTolerance, 'DataScale', 1);
        
        % Assert an error if the timeing does not align between the tracker
        % and observer
        assert(all(matched), ...
            'Track %d contains timestamps that do not match slice_times.', k);
        
```

`ismembertol` finds, for every sample time, the slice with that time; every sample must match, otherwise the tracker and this function disagree about the slices and an assertion fires.

### 8. Need Two Samples

*Lines 68–73*

```matlab
        % Reject tracks with single samples as this means there is no
        % motion to assess anyways
        if size(h, 1) < 2
            continue;
        end

```

A single sample gives no motion to use.

### 9. Fill The Table

*Lines 74–81*

```matlab
        % Store the measurements -- all unobserved slices remain NaN
        obs(frame_idx, k, :) = reshape(h(:, 2:5), [], 1, 4);

        % Mark the track as valid if it has been observed
        keep(k) = true;

    end

```

The four columns of the history go into the track's column at the matched slice rows.

### 10. Compact The Table

*Lines 82–86*

```matlab
    % Finally we remove rejected tracks and keep their IDs
    track_ids = find(keep);
    obs       = obs(:, keep, :);

end
```

Only kept tracks remain as columns; their original ids are returned.

## Called By

- [[main|main]]

---
*Generated by `documentation/_tools/make_docs.py` from `+track/build_observations.m` and `documentation/_src/track-build_observations.txt`.*
