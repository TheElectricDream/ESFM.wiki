# adjust.setup_problem

*File `+adjust/setup_problem.m` · 163 lines · package `+adjust`*

| ℹ️ **Standard Technique** |
| --- |
| This function implements a known method or plain bookkeeping; the novelty of the pipeline lies elsewhere. |

## What It Does

Collects everything an adjustment needs that stays constant while it iterates: the unpacked observations and their edge directions, the spline weights at every observation time, the map from the global parameter vector to the solver's columns (frozen parameters map to nothing), the prior weights, and the layout of the residual vector. The residual, Jacobian and solver functions all read this struct.

## Line By Line

Every line of the file, in order. The code is quoted from the file itself.

### 1. Signature And Help

*Lines 1–27*

```matlab
function [prob] = setup_problem(trajectory, landmarks, observations, ...
                    free_parameters, free_landmarks, cam, acfg)

    %   This function collects all the parameters needed for the bundle
    %   adjustment stage: the unpacked observations, the whitened
    %   measurement directions, the map from global parameter indices to
    %   Jacobian columns, and the spline weights at every observation time.
    %   The residual, Jacobian, and LM stages are all read from the output
    %   struct.
    %
    %   Inputs: 
    %       TRAJECTORY -> Struct, created in 'traj.create_trajectory' and
    %           contains the current motion estimate
    %       LANDMARKS -> [N, 3], landmark coordinates in the object frame
    %       OBSERVATIONS -> [M, 6], rows [time_s, landmark_id, u, v, nx,
    %           ny]
    %       FREE_PARAMETERS -> [P, 1], trajectory indices as defined in
    %           'traj.select_free_parameters'
    %       FREE_LANDMARKS -> [L, 1], indices for the landmarks which are
    %           allowed to change
    %       CAM -> Struct, camera model as defined in the configuration
    %       ACFG -> Struct, contains the bundle adjustment parameters
    %
    %   Outputs:
    %       PROB -> Struct, contains the constant data needed for the
    %           bundle adjustment

```

Trajectory, landmarks, observations, free parameters and landmarks, camera and settings.

### 2. Shape Check

*Lines 28–31*

```matlab
    % The main thing we need to check to start off is that we have
    % observations which are the correct size
    assert(size(observations, 2) == 6, 'Observations must be M-by-6.');

```

Observations must be M×6 rows `[time, id, u, v, nx, ny]`.

### 3. Unpack The Observations

*Lines 32–38*

```matlab
    % Next we want to split up the observation rows into their columns,
    % noting the renormalization (just to be sure)
    prob.t   = observations(:,1);  % time of observation
    prob.ids = observations(:,2);  % ID for track
    prob.uv  = observations(:,3:4);  % pixel coordinates of track
    prob.nn  = geom.unit_rows(observations(:,5:6));  % normals
    
```

Time, landmark id, pixel and the unit edge normal per observation.

### 4. Sizes And Spline Weights

*Lines 39–51*

```matlab
    % Now set up the problem sizes, remembering that the trajecotyr uses
    % 8+4K global parameters, which is followed by [x, y, z] for each
    % landmark
    prob.M               = size(observations, 1);
    prob.N               = size(landmarks, 1);
    prob.K               = trajectory.K;
    prob.h               = trajectory.h;
    prob.n_traj          = 8 + 4*prob.K;
    assert(all(ismember(free_parameters, 1:prob.n_traj)) && ...
        numel(unique(free_parameters)) == numel(free_parameters), ...
        'Free parameters must be unique trajectory indices.');
    [prob.b0_idx, prob.b0_val] = traj.spline_basis(trajectory,trajectory.t0);
    [prob.b_idx, prob.b_val] = traj.spline_basis(trajectory,prob.t);
```

Counts, the knot number K, the 8 + 4K trajectory parameters, a uniqueness check on the free indices, the spline indices and weights at `t0` (for the gauge rows) and at every observation time.

### 5. Freeze Unsupported Knots

*Lines 52–59*

```matlab
    prob.support_end = 0;
    if prob.M > 0, prob.support_end = max(prob.b_idx,[],'all'); end
    % Requested horizon may extend beyond the last usable observation.
    % Freeze unsupported spline columns rather than damping empty columns.
    angular_future=free_parameters>8+prob.support_end & free_parameters<=8+prob.K;
    translation_future=free_parameters>8+prob.K+3*prob.support_end;
    free_parameters=free_parameters(~angular_future & ~translation_future);

```

The highest knot any observation touches; free angular or translation coefficients beyond it have no data and are frozen rather than damped as empty columns.

### 6. Free Sets And Column Count

*Lines 60–65*

```matlab
    prob.free_parameters = free_parameters(:);
    prob.free_landmarks  = free_landmarks(:);
    prob.n_free_motion   = numel(prob.free_parameters);
    prob.n_free          = prob.n_free_motion +...
                            3 * numel(prob.free_landmarks);
    
```

The free motion parameters, the free landmarks, and the total number of solver columns (three per free landmark).

### 7. Empty Problem

*Lines 66–72*

```matlab
    % If there is nothing to optimize, then the inputs should be returned
    % unchanged
    prob.empty = prob.n_free == 0 || prob.M == 0;
    if prob.empty
        return;
    end

```

Nothing free, or no observations: flag it and return.

### 8. Id Checks

*Lines 73–81*

```matlab
    % There are some asserts that we should check here, because having
    % duplicates would result in the Jacobian column being empty and the
    % normal matrix being singular
    assert(all(prob.ids >= 1 & prob.ids <= prob.N & prob.ids == round(prob.ids)), ...
        'Observation landmark IDs must index rows of LANDMARKS.');
    assert(all(ismember(prob.free_landmarks, 1:prob.N)) && ...
        numel(unique(prob.free_landmarks)) == numel(prob.free_landmarks), ...
        'Free landmarks must be unique landmark indices.');

```

Observation ids must index the landmark rows; free landmark ids must be valid and unique (a duplicate would make an empty Jacobian column and a singular normal matrix).

### 9. Normal And Tangent Directions

*Lines 82–87*

```matlab
    % The measurement directions: image residuals stay in pixels. A
    % common pixel-noise scale would only rescale the image cost against
    % the priors, which the prior weights already set, so there is none
    prob.wn = prob.nn;
    prob.wt = acfg.tangent_weight * [-prob.nn(:, 2), prob.nn(:, 1)];

```

Each observation's residual is measured across the edge (the normal, weight 1) and along it (the tangent, weight `tangent_weight`): the pixel residual projected on these two directions.

### 10. Cauchy Scale

*Lines 88–101*

```matlab
    % The Cauchy scale, in the same (pixel) units as the residuals
    prob.cauchy_sq = acfg.cauchy_px^2;

    % Now we need to build the Jacobian, rememberin that '0' in the
    % parameter vector indicates a frozen parameter - we build the Jacobian
    % starting with the free motion paramters, followed by three columns
    % for each landmark
    prob.param_to_col = zeros(prob.n_traj + 3*prob.N, 1);
    prob.param_to_col(prob.free_parameters) = 1:prob.n_free_motion;
    for d = 1:3
        prob.param_to_col(prob.n_traj + 3 * (prob.free_landmarks - 1) + d) = ...
            prob.n_free_motion + 3 * (0:numel(prob.free_landmarks) - 1)' + d;
    end

```

Squared once.
 Parameter To Column Map| Parameter To Column Map
A lookup from every global parameter index (trajectory, then 3 per landmark) to its solver column, or 0 when frozen.

### 11. Times, Velocity Prior Operator

*Lines 102–112*

```matlab
    % The times for the knots don't change during an optimization run, only
    % the coefficients change - so we can calculate the spline indices and
    % weights once for each observation time
    prob.tau                   = prob.t - trajectory.t0;
    prob.velocity_weight = acfg.velocity_weight;
    % First differences are the derivative spline's control coefficients.
    % Adding V penalizes physical velocity, regardless of the V/m split.
    prob.D_velocity = spdiags([-ones(prob.K,1), ones(prob.K,1)], [0 1], prob.K, prob.K)/prob.h;
    prob.D_velocity(prob.K,:)=0;
    prob.b0_derivative = [-0.5 0 0.5 0]/prob.h;

```

Time since `t0` per observation; the velocity weight; `D_velocity`, the first-difference operator on the translation coefficients (its last row zeroed), whose rows give the spline's velocity control values; the derivative weights of the basis at `t0` for the velocity gauge.

### 12. Residual Layout

*Lines 113–125*

```matlab
    % The residual vector is now laid out in the following order for
    % computational efficiency
    %   2M      image rows, normal and tangent interleaved per observation
    %   K-2     angular curvature (second difference of k)
    %   3(K-2)  translation curvature (second difference of m)
    %   K       angular pull toward zero
    %   3K      total translation velocity control coefficients
    %   1       angular correction at t0 is zero (gauge)
    %   3       translation correction at t0 is zero (gauge)
    %   3       translation correction derivative at t0 is zero (gauge)
    %   1       landmark centroid along the rotation axis
    prob.n_img = 2*prob.M;

```

The comment lists the order: 2M image rows (normal and tangent interleaved), then the prior rows (curvature, pull, velocity, gauges, centroid), then M depth rows.

### 13. Camera And Depth Settings

*Lines 126–136*

```matlab
    % Finally we complete the structure by adding in the trajectory axis
    % and the camera intrinsics
    prob.reference_axis = trajectory.a(:);
    prob.focal          = cam.focal;
    prob.principal      = cam.principal;  

    % Camera model and depth limit used by the residuals
    prob.cam          = cam;
    prob.min_depth    = acfg.min_depth;
    prob.depth_weight = acfg.depth_weight;

```

Reference axis, focal and principal point, the camera, the minimum depth and hinge weight.

### 14. Depth Rows

*Lines 137–139*

```matlab
    % Store the depth violation parameters
    prob.n_depth = prob.M;

```

One hinge row per observation.

### 15. Prior Weights And Counts

*Lines 140–149*

```matlab
    % Store the prior weights
    prob.lambda_rotation    = acfg.lambda_rotation;
    prob.lambda_translation = acfg.lambda_translation;
    prob.pull_fraction      = acfg.pull_fraction;
    prob.gauge_weight       = acfg.gauge_weight;
    prob.centroid_weight    = acfg.centroid_weight;
    prob.n_prior            = 4 * (prob.K - 2) + 4 * prob.K + 7 + 1;
    prob.n_res              = prob.n_img + prob.n_prior + prob.n_depth;

    %-----%
```

The curvature, pull, gauge and centroid weights; the number of prior rows (four per interior knot for curvature, four per knot for pull and velocity, seven gauge rows, one centroid row) and the total residual count.

### 16. Block Layout For The Schur Solver

*Lines 150–163*

```matlab
    % Block layout for the Schur solver (adjust.schur_setup): the spline
    % segment of every observation (its four knots are b_idx(:, 1:4), so
    % rows of one segment share the same motion columns) and the free-
    % landmark slot of every landmark (0 when the landmark is frozen)
    prob.seg              = prob.b_idx(:, 1);
    prob.lm_slot          = zeros(prob.N, 1);
    prob.lm_slot(prob.free_landmarks) = 1:numel(prob.free_landmarks);
    prob.n_free_landmarks = numel(prob.free_landmarks);
    %-----%




end
```

The spline segment of every observation (rows of one segment share the same motion columns), and each landmark's slot among the free landmarks (0 if frozen).

## Parameters It Reads

From [[config|config]], with the value there and its description:

| parameter | default | meaning |
| --- | --- | --- |
| `cfg.adjust.cauchy_px` | `4.0` | FIXED: robust scale [px], also used by the warm fits; 2 insensitive |
| `cfg.adjust.centroid_weight` | `50` | FIXED: gauge (centroid along axis), just "large" |
| `cfg.adjust.depth_weight` | `50` | FIXED: hinge weight [px/unit]; x10 and /10 bit-identical (never active) |
| `cfg.adjust.gauge_weight` | `5e3` | FIXED: gauge (t0) constraint, just "large"; /10 lets the scale gauge drift |
| `cfg.adjust.lambda_rotation` | `250` | FIXED: angular curvature weight [px per deg/s^2]; x3 and /3 insensitive |
| `cfg.adjust.lambda_translation` | `1` | Translation curvature [px per permille/s^2], validated with moving rendered events |
| `cfg.adjust.min_depth` | `0.2` | FIXED: depth limit [model units, range at t0 = 1]; never active here |
| `cfg.adjust.pull_fraction` | `0.1` | FIXED: pull toward zero correction, relative to the curvature weights; /10 and x3 insensitive |
| `cfg.adjust.tangent_weight` | `0.15` | FIXED: along-edge/across-edge noise ratio; 0.10 and 0.25 mildly worse |
| `cfg.adjust.velocity_weight` | `3000` | Total translation velocity [px/(range/s)] |
## Calls

- [[geom.unit_rows|geom-unit_rows]]
- [[traj.spline_basis|traj-spline_basis]]
## Called By

- [[adjust.refine|adjust-refine]]

---
*Generated by `documentation/_tools/make_docs.py` from `+adjust/setup_problem.m` and `documentation/_src/adjust-setup_problem.txt`.*
