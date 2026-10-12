# surface.fit_cells

*File `+surface/fit_cells.m` · 191 lines · package `+surface`*

| 🔬 **Novel In This Pipeline** |
| --- |
| Normalised space-time fit with a warped-support test. Time is scaled by `sigma_s` so that one pixel and `sigma_s` seconds have the same length; the plane fit is a plain eigen-decomposition of the 3×3 covariance in that space, so the shape thresholds do not depend on the scene's speed. The last test is the pipeline's own: each event is moved to the cell's mean time with the fitted velocity, and the cell is kept only if enough events land on the same pixel (the motion compensation actually sharpens). This rejects blobs and flicker that still look planar. |

## What It Does

Fits one plane to the events of every space-time box ("cell") of a grid and turns the plane's tilt into a velocity. An edge moving across the sensor leaves events on a plane in (x, y, t); the plane's normal says how fast the edge moves across itself. The function also measures how clean each plane is, and how well the fitted velocity sharpens the edge when the cell's events are moved back to one instant.

## The Idea In Equations

For the events of a cell, with time scaled as τ = t/σ, the 3×3 covariance of (x, y, τ) has eigenvectors along the principal axes of the event cloud. The eigenvector of the smallest eigenvalue is the plane normal n = (nx, ny, nτ). Moving along the plane by δx changes τ by −nx/nτ·δx, so the edge moves with gradient g = −(nx, ny)/nτ · σ seconds per pixel, and the normal flow is v = g/|g|² pixels per second.

## Line By Line

Every line of the file, in order. The code is quoted from the file itself.

### 1. Signature And Help

*Lines 1–22*

```matlab
function [f, dbg] = fit_cells(t, x, y, scfg, offset, compute_support)
    %   Creates a 3D volume of events, identifies planes, and fits to these
    %   plane. Edges at any given time step draw a line in X-Y -- as time
    %   progresses, these lines draw plane. This algorithm tries to
    %   estimate the velocity of those edges based on the tilt of the
    %   plane.
    %
    %   Inputs: 
    %       T -> [N, 1], timestamps for all events
    %       X -> [N, 1], x-pixel location for all events
    %       Y -> [N, 1], y-pixel location for all events
    %       SCFG -> Struct, contains parameters for surface estimation
    %       OFFSET -> [3, 1], offsets for shifting grid
    %       COMPUTE_SUPPORT -> optional logical scalar, defaults to true.
    %           False skips motion compensation and support counting for
    %           the single-grid baseline. F.support is then NaN per event,
    %           and the warped-coordinate/count debug arrays are empty.
    %
    %   Outputs:
    %       F -> Struct, outputs of velocity estimation algorithm
    %       DGB -> Struct, contains intermediate debug variables

```

Events of one polarity, the surface settings, the grid offset and whether to compute the warped support. Returns per-event results and optional debug data.

### 2. Default For The Support Flag

*Lines 23–27*

```matlab
    if nargin < 6
        compute_support = true;
    end
    validateattributes(compute_support, {'logical'}, {'scalar'});
    
```

Support is computed unless the caller says otherwise; the flag is checked to be a logical scalar.

### 3. Which Cell Each Event Is In

*Lines 28–32*

```matlab
    % Find the index bounds for the spatiotemporal kernel
    ix = floor((x + offset(1)) / scfg.cell_px);
    iy = floor((y + offset(2)) / scfg.cell_px);
    it = floor((t + offset(3)) / scfg.cell_s);

```

Integer cell indices in x, y and t, after shifting by the grid offset. `floor` of position over cell size is the cell number.

### 4. One Id Per Cell

*Lines 33–37*

```matlab
    % Group all events that are in the same spatiotemporal kernel and
    % assign those events a unique identifier 
    inv = findgroups(it, iy, ix); 
    C   = max(inv);

```

`findgroups` gives every event the number of its (t, y, x) cell; `C` is the number of cells.

### 5. Normalised Time

*Lines 38–41*

```matlab
    % Convert the time into pixel-equivalent units -- this basically
    % defines the speeds that the algorithm will pick up best
    tau = t / scfg.sigma_s;

```

τ = t/σ puts time on the same scale as pixels, so the plane fit is isotropic.

### 6. A Sum-Per-Cell Helper

*Lines 42–47*

```matlab
    % Calculate the covariance for each kernel (box) of events
    % Create a [C x 1] vector where the jth element is the sum of w over
    % all events -- we define an anonymous function to accomplish this
    % calculation
    S = @(w) accumarray(inv, w, [C 1]);

```

`S(w)` sums any per-event quantity over the events of each cell with `accumarray`; everything below is written with it, so there is no loop over events.

### 7. Events Per Cell

*Lines 48–52*

```matlab
    % We can then use the anonymous function to calculate the histogram of
    % "inv" -- setting w = 1 basically means we add one to each cell for
    % every event
    n = S(1);

```

Summing ones counts the events of each cell.

### 8. Avoid Dividing By Zero

*Lines 53–56*

```matlab
    % Then we calculate a safe historgram that contains no zeros -- we
    % don't want to divide by zero
    n_safe = max(n, 1);

```

Cells with no events get a count of 1 for the divisions that follow (their results are never used).

### 9. Cell Centroids

*Lines 57–61*

```matlab
    % Calculate the means
    mx = S(x) ./ n_safe;  
    my = S(y) ./ n_safe; 
    mt = S(tau) ./ n_safe;

```

Mean x, y and τ per cell.

### 10. Deviations

*Lines 62–66*

```matlab
    % Calculate the deviation from the means
    dx = x - mx(inv);  
    dy = y - my(inv);  
    dtt = tau - mt(inv);

```

Each event minus its cell's centroid; `mx(inv)` looks up the centroid of the event's cell.

### 11. Variances

*Lines 67–74*

```matlab
    % Calculate the second moments -- for a set of n points, the covariance
    % between coordinates a & b is (1/n)*sum(a_i - a_mean)*(b_i - b_mean).
    % Recall that the diagonal entries are variances (spread) -- sqrt(cxx)
    % is basically RMS distance of events from the x-centroid of the box
    cxx = S(dx.*dx) ./ n_safe;  
    cyy = S(dy.*dy) ./ n_safe;  
    ctt = S(dtt.*dtt) ./ n_safe;

```

The diagonal of the covariance: spread of the cell's events in x, y and τ.

### 12. Covariances

*Lines 75–85*

```matlab
    % Calculate the off-diagonal entries, i.e. the covariances -- cxy
    % positive means there is an edge, zero means it's either a blob or an
    % edge aligned with an axis
    cxy = S(dx.*dy) ./ n_safe;  
    
    % The cxt and cyt values indicate if x or y increases as time
    % increases -- for example, an edge moving in +x creates events that
    % grow with time
    cxt = S(dx.*dtt) ./ n_safe;  
    cyt = S(dy.*dtt) ./ n_safe;

```

`cxy` says whether the events form a tilted line in the image; `cxt`, `cyt` whether x or y grows with time, which is motion.

### 13. Defaults Before The Eigen-Fit

*Lines 86–94*

```matlab
    % Because the covariance is symmetric, the eigenvalues would return the
    % principal directions of the ellipsoids own axes and the variance of
    % the cloud along those axis

    % Start by initializing matrices
    nrm   = repmat([0 0 1], C, 1); 
    w_mid = zeros(C,1); 
    w_min = ones(C,1);

```

Every cell starts with a normal along time (no motion), a zero middle eigenvalue and a smallest eigenvalue of 1 (a thick cloud), so cells that are never fitted fail the tests below.

### 14. Loop Over Well-Filled Cells

*Lines 95–98*

```matlab
    % Then, we loop over boxes that have sufficient events -- we need
    % enough events to fit a plane reliably.
    for c = find(n >= scfg.min_events_per_cell)'
        
```

Only cells with at least `min_events_per_cell` events are fitted; fewer would give an unreliable covariance.

### 15. The 3×3 Covariance

*Lines 99–104*

```matlab
        % Create the covariance matrix for the current cell which contains
        % sufficient events
        covar = [cxx(c), cxy(c), cxt(c);
                 cxy(c), cyy(c), cyt(c);
                 cxt(c), cyt(c), ctt(c)];

```

Assembled from the six sums.

### 16. Eigen-Decomposition

*Lines 105–108*

```matlab
        % Then use the built-in eig function to extract the principle
        % direction and the variances
        [V, D] = eig((covar + covar') / 2);

```

The matrix is symmetrised against rounding and decomposed; `eig` returns the eigenvalues in ascending order.

### 17. Eigenvalues

*Lines 109–111*

```matlab
        % Extract the diagonals
        d = diag(D);

```

As a vector: smallest first.

### 18. The Plane Normal

*Lines 112–114*

```matlab
        % Store the normals for the principle axis
        nrm(c,:) = V(:,1)';

```

The eigenvector of the smallest eigenvalue is the direction of least spread, i.e. the plane's normal.

### 19. Plane Thickness

*Lines 115–118*

```matlab
        % Store the thickness of the plane -- if it's close to zero, it is
        % a clean edge, if it is a large number it is a blob
        w_min(c) = d(1);

```

The smallest eigenvalue: near zero for a clean edge, large for a blob.

### 20. Width Along The Plane

*Lines 119–125*

```matlab
        % Store the spread along the planes edge -- if this is small, it
        % means the events form a line and not a plane, which could be a
        % single pixel flickering or a corner
        w_mid(c) = d(2);

    end

```

The middle eigenvalue: small means the events form a line rather than a sheet (a flickering pixel or an isolated corner).

### 21. Planarity

*Lines 126–129*

```matlab
    % Now that we have the results for all the valid cells, we can set some
    % constraints on what is acceptable
    planarity = w_min ./ max(w_mid, 1e-12);  % If ratio is >>, it's not a sheet

```

Thickness divided by width: small for a thin sheet, large for a blob or a line.

### 22. Which Cells Are Valid

*Lines 130–134*

```matlab
    % A hot pixel spreads only in time, so its normal lies in the image
    % plane and the time-normal test below already rejects it
    ok        = (n >= scfg.min_events_per_cell) & ...
                (abs(nrm(:, 3)) > scfg.min_time_normal);

```

A cell is valid when it had enough events and its normal has a real time component: a plane containing the time axis means something that does not move (a static flickering edge or a hot pixel) and is rejected.

### 23. Guard The Time Component

*Lines 135–139*

```matlab
    % Now we can calculate the velocity along the planes that we have
    % identified -- first we protect against a zero division
    nz = nrm(:, 3);  
    nz(abs(nz) <= 1e-9) = 1e-9;

```

The division by nτ below must not hit zero.

### 24. Gradient

*Lines 140–142*

```matlab
    % Now we want to calculate the gradient in seconds per pixel
    g  = -nrm(:, 1:2) * scfg.sigma_s ./ nz;       % [s/px]

```

Seconds per pixel in x and y, from the normal, rescaled by σ back to real seconds.

### 25. Velocity

*Lines 143–146*

```matlab
    % Properly convert the inverse speed into a velocity
    g2 = sum(g.^2, 2);
    vel = g ./ max(g2, 1e-12);                    % [px/s]

```

The normal flow is the gradient divided by its squared length: pixels per second along the direction the edge moves.

### 26. Why Motion Compensation

*Lines 147–153*

```matlab
    % Finally, we can validate that our velocities are correct by applying
    % motion compensation theory -- basically, if we take a pixel and move
    % it back in time with the calculate velocity, all the events from the
    % same edges should land on the same pixel. If there is smearing, then
    % the velocity is wrong or it's not an edge. We basically want a sharp
    % output 
    
```

The comment explains the check: moving each event back to one instant with the right velocity makes the edge sharp.

### 27. Velocity Per Event

*Lines 154–156*

```matlab
    % Associate each event with its cell's velocity.
    v_ev = vel(inv, :);  

```

Every event takes its cell's velocity.

### 28. Warp And Count

*Lines 157–168*

```matlab
    if compute_support
        % Warp each event to its cell's mean timestamp.
        tc = mt(inv) * scfg.sigma_s;
        xw = round(x - v_ev(:,1) .* (t - tc));
        yw = round(y - v_ev(:,2) .* (t - tc));

        % Count events sharing a cell and rounded warped pixel.
        wkey = inv * 1e7 + (yw + 1000) * 3000 + (xw + 1000);
        [~, ~, winv] = unique(wkey);
        wcnt = accumarray(winv, 1);
        event_support = wcnt(winv);
    else
```

Each event is moved to its cell's mean time along its velocity and rounded to a pixel. A key combining the cell id and the warped pixel groups events that land on the same pixel of the same cell; the count of that group is the event's support.

### 29. Support Skipped

*Lines 169–176*

```matlab
        % Support is uncomputed, rather than a measured zero count.
        xw = [];
        yw = [];
        winv = [];
        wcnt = [];
        event_support = nan(size(inv));
    end

```

For the baseline comparison the support is NaN so it cannot be mistaken for zero.

### 30. Per-Event Outputs

*Lines 177–182*

```matlab
    % Return results 
    f.ok = ok(inv);  
    f.vel = v_ev;  
    f.planarity = planarity(inv);  
    f.support = event_support;

```

Validity, velocity, planarity and support, each looked up through the event's cell id.

### 31. Debug Struct

*Lines 183–191*

```matlab
    % (Optional) Return debug variables 
    if nargout > 1
        dbg = struct('inv',inv,'n',n,'mx',mx,'my',my,'mt',mt*scfg.sigma_s, ...
            'nrm',nrm,'w_min',w_min,'w_mid',w_mid,'planarity',planarity, ...
            'ok',ok,'vel',vel,'xw',xw,'yw',yw,'wcnt',wcnt,'winv',winv);
    end


end
```

The per-cell quantities, for the inspection scripts.

## Parameters It Reads

From [[config|config]], with the value there and its description:

| parameter | default | meaning |
| --- | --- | --- |
| `cfg.surface.cell_px` | `8` | FIXED: spatial cell [px]; 6 and 10 mildly worse |
| `cfg.surface.cell_s` | `0.8` | temporal window of a surface cell [s]; scale as 1/(image speed) |
| `cfg.surface.min_events_per_cell` | `15` | FIXED: minimum for a stable 3x3 covariance; 10 mildly worse |
| `cfg.surface.min_time_normal` | `0.05` | FIXED: rejects static/flickering edges (planes containing the time axis); REQUIRED |
| `cfg.surface.sigma_s` | `cfg.surface.cell_s * 0.0375` | DERIVED: 0.03 s at cell_s = 0.8 s |
## Called By

- [[surface.compute|surface-compute]]
- [[surface.compute_baseline|surface-compute_baseline]]

---
*Generated by `documentation/_tools/make_docs.py` from `+surface/fit_cells.m` and `documentation/_src/surface-fit_cells.txt`.*
