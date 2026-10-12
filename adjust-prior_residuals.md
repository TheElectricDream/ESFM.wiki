# adjust.prior_residuals

*File `+adjust/prior_residuals.m` · 62 lines · package `+adjust`*

| 🔬 **Novel In This Pipeline** |
| --- |
| Priors tuned to a spinning rigid target. The angular curvature weight is large (250 px per deg/s²) because the lab spin is nearly constant, the translation curvature is weak (1 px per permille/s²) and a strong total-velocity prior (3000) encodes a stationary target; this combination was found on 2026-10-05/06 to be what stops the translation from drifting along the bas-relief valley. The velocity prior acts on the physical velocity (drift V plus spline slope), so a free V cannot bypass it. The gauges fix the model's seven internal freedoms: angle and position at `t0`, the velocity gauge that makes V the initial velocity, and the centroid along the axis. |

## What It Does

The regularisation rows: a curvature penalty on both splines (smooth motion), a pull of the angular correction toward zero (the mean rate should carry the rotation), a penalty on the total translation velocity (the target is nearly stationary), and gauge rows that pin the correction and its slope at `t0` and the landmark centroid along the spin axis, so the problem has no free-floating directions.

## Line By Line

Every line of the file, in order. The code is quoted from the file itself.

### 1. Signature And Help

*Lines 1–22*

```matlab
function [r] = prior_residuals(prob, tr, X)
    %   This function is used to calculate the prior residuals that are
    %   used to regularize the trajectory and fix the gauge freedoms of the
    %   reconstruction, which follow the image residuals in the full
    %   residual vector.
    %
    %   Inputs:
    %       PROB -> Struct, as described in adjust.setup_problem
    %       TR -> Struct, trajectory to evaluate
    %       X -> [N, 3], landmark coordinates 
    %
    %   Outputs:
    %       R -> [n_prior, 1], whitened prior residuals, in order:
    %              K-2     angular curvature
    %              3(K-2)  translation curvature, [x y z] per knot
    %              K       angular pull toward zero
    %              3K      total velocity control coefficients, [x y z]
    %              1       angular correction at t0 (gauge)
    %              3       translation correction at t0 (gauge)
    %              3       translation correction derivative at t0 (gauge)
    %              1       landmark centroid along the axis (gauge)

```

The rows are listed in order in the help.

### 2. Coefficients And Spacing

*Lines 23–27*

```matlab
    % First we extract some parameters
    k = tr.k;
    m = tr.m;
    h = prob.h;
    
```

The angular and translation coefficients and the knot spacing.

### 3. Weights In Pixel Units

*Lines 28–31*

```matlab
    % Then we extract the weights and include the unit conversions
    w_rot = prob.lambda_rotation * (180 /pi);
    w_trans = prob.lambda_translation * 1000;
    
```

The curvature weights are converted so that the configuration values read as "pixels per deg/s²" and "pixels per permille/s²".

### 4. Curvature Rows

*Lines 32–40*

```matlab
    % Curvature: the second difference of the coefficients divided by h^2
    % is exactly the spline's second derivative at each knot time, so
    % these rows penalize angular and translational acceleration
    r_curv_rot   = w_rot * diff(k, 2, 1) / h^2;
    cm = diff(m, 2, 1);
    % Future frozen zeros are allocation, not observed endpoint conditions.
    cm(prob.support_end-1:end, :) = 0;
    r_curv_trans = w_trans * reshape(cm', [], 1) / h^2;

```

The second difference of consecutive coefficients over h² is the spline's second derivative at the knots: an acceleration penalty. Translation curvature rows beyond the supported knots are zeroed (unsupported future coefficients are not an endpoint condition).

### 5. Pull And Velocity Rows

*Lines 41–47*

```matlab
    % Keep angular pull. Translation uses total velocity rather than
    % correction amplitude, so an unpenalized V cannot bypass the prior.
    r_pull_rot   = prob.pull_fraction * w_rot * k;
    velocity = prob.D_velocity*m + tr.V;
    velocity(prob.support_end:end,:) = 0;
    r_velocity = prob.velocity_weight * reshape(velocity', [], 1);

```

A weak pull of every angular coefficient toward zero; the translation velocity rows are `D_velocity·m + V`, the spline's velocity control values plus the drift, zeroed beyond the support, times the velocity weight.

### 6. Gauge At t₀

*Lines 48–53*

```matlab
    % Gauge: the spline correction at t0 must be zero, so that R(t0) = I
    % and T(t0) = [cx, cy, 1] -- this fixes the frame orientation about
    % the axis and, through the depth, the scale
    r_gauge_rot   = prob.gauge_weight * (prob.b0_val * k(prob.b0_idx'));
    r_gauge_trans = prob.gauge_weight * (prob.b0_val * m(prob.b0_idx', :))';
    
```

The angular and translation corrections evaluated at `t0` must be zero, so the rotation at `t0` is the identity and the position is `[c, 1]`; this also fixes the scale through the unit depth.

### 7. Velocity Gauge

*Lines 54–56*

```matlab
    % Resolve V += dv, m_j -= knot_time_j*dv, which leaves T(t) unchanged.
    % This makes V the initial velocity while permitting curved motion.
    r_velocity_gauge = prob.gauge_weight * (prob.b0_derivative * m(prob.b0_idx', :))';
```

Without it, adding a velocity to V and subtracting the same ramp from the spline leaves T(t) unchanged; the slope of the correction at `t0` is forced to zero, so V is the initial velocity.

### 8. Centroid Gauge

*Lines 57–59*

```matlab
    % Axial-origin gauge: pin the landmark centroid along the spin axis.
    r_centroid = prob.centroid_weight * (tr.a(:)' * mean(X, 1)');

```

Sliding every landmark along the spin axis (and the origin with it) changes nothing visible, so the landmark centroid's coordinate along the axis is pinned.

### 9. Stack

*Lines 60–62*

```matlab
    r = [r_curv_rot; r_curv_trans; r_pull_rot; r_velocity; ...
        r_gauge_rot; r_gauge_trans; r_velocity_gauge; r_centroid];
end
```

All prior rows in the documented order.

## Called By

- [[adjust.residuals|adjust-residuals]]

---
*Generated by `documentation/_tools/make_docs.py` from `+adjust/prior_residuals.m` and `documentation/_src/adjust-prior_residuals.txt`.*
