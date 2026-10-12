# adjust.image_jacobian

*File `+adjust/image_jacobian.m` · 151 lines · package `+adjust`*

| ℹ️ **Standard Technique** |
| --- |
| This function implements a known method or plain bookkeeping; the novelty of the pipeline lies elsewhere. |

## What It Does

The derivatives of the image and depth residuals as sparse triplets, for the sparse solver path. Every entry factors into two pieces: how the residual reacts to the camera-frame point moving (`G`, one per residual type) and how the point moves when a parameter changes (`dY/dparameter`, one per parameter type). The Schur path uses the same values through [[adjust.image_blocks|adjust-image_blocks]].

## The Idea In Equations

With `Y = R(a, θ)·X + T`, the image residual `r = n·(uv − π(Y))` depends on the parameters only through Y, so `∂r/∂p = −G·∂Y/∂p` with `G = ∂(n·π(Y))/∂Y = [n_x f_x/Z, n_y f_y/Z, −(n_x f_x Y_x + n_y f_y Y_y)/Z²]`. The pieces: `∂Y/∂θ = a × (RX)`, `∂Y/∂a` along a tangent t from differentiating Rodrigues' formula, `∂Y/∂X = R`, `∂Y/∂T = I`, and the chain rule through θ = ωτ + Σ kⱼBⱼ and T = [c,1] + Vτ + Σ mⱼBⱼ.

## Line By Line

Every line of the file, in order. The code is quoted from the file itself.

### 1. Signature And Help

*Lines 1–23*

```matlab
function [rows, cols, vals] = image_jacobian(prob, tr, X)
    %   This function builds the Jacobian of the image and depth residuals
    %   as sparse triplets. Every entry factors into two pieces, since
    %   the residuals depend on the parameters only through the camera-
    %   frame point Y = R X + T:
    %
    %       dr/d(parameter) = -G * dY/d(parameter)
    %
    %   where G (one per residual type) says how the residual reacts to
    %   the point moving, and dY/d(parameter) (one per parameter type)
    %   says how the point moves when the parameter changes.
    %
    %   Inputs:
    %       PROB -> Struct from adjust.setup_problem
    %       TR -> Struct, trajectory at which to linearize
    %       X -> [N, 3], landmark coordinates at which to linearize
    %
    %   Outputs:
    %       ROWS -> [Q, 1], rows in the FULL residual vector
    %       COLS -> [Q, 1], GLOBAL parameter indices (before mapping to
    %              free columns with prob.param_to_col)
    %       VALS -> [Q, 1], derivative values

```

The factorisation is explained in the help block.

### 2. Sizes

*Lines 24–26*

```matlab
    M = prob.M;
    K = prob.K;

```

Observations and knots.

### 3. Points In The Camera Frame

*Lines 27–32*

```matlab
    % Pose, camera-frame points, and the rotated (untranslated) points
    [R, T, theta] = adjust.observation_pose(prob, tr);
    Xo = X(prob.ids, :);
    Y  = geom.apply_pose(R, T, Xo);
    RX = Y - T;

```

Poses at the observation times, the camera-frame points, and `RX` (without the translation) which the rotation derivative needs.

### 4. Clamped Depth

*Lines 33–39*

```matlab
    % Depth used by the projection -- frozen at the limit past it, where
    % the projection no longer depends on depth
    valid = Y(:, 3) >= prob.min_depth;
    z     = max(Y(:, 3), prob.min_depth);
    fx    = prob.cam.focal(1);
    fy    = prob.cam.focal(2);

```

Below the minimum depth the projection no longer depends on depth, so the depth entry of G is switched off there (`.* valid`).

### 5. The Three G Rows

*Lines 40–46*

```matlab
    % ----- Factor 1: how each residual type reacts to the point -----
    G_n = [prob.wn(:, 1) * fx ./ z, prob.wn(:, 2) * fy ./ z, ...
           -(prob.wn(:, 1) * fx .* Y(:, 1) + prob.wn(:, 2) * fy .* Y(:, 2)) ./ z.^2 .* valid];
    G_t = [prob.wt(:, 1) * fx ./ z, prob.wt(:, 2) * fy ./ z, ...
           -(prob.wt(:, 1) * fx .* Y(:, 1) + prob.wt(:, 2) * fy .* Y(:, 2)) ./ z.^2 .* valid];
    G_d = [zeros(M, 2), prob.depth_weight * ~valid];

```

For the normal residual, the tangent residual (same form with the tangent direction) and the depth hinge (only the depth entry, only where the hinge is active).

### 6. The Axis

*Lines 47–49*

```matlab
    % ----- Factor 2: how the point moves for each parameter type -----
    a = tr.a(:);

```

As a column.

### 7. Angle Derivative

*Lines 50–54*

```matlab
    % Rotation angle: dY/dtheta = a x (R X)
    dY_dtheta = [a(2) * RX(:, 3) - a(3) * RX(:, 2), ...
                 a(3) * RX(:, 1) - a(1) * RX(:, 3), ...
                 a(1) * RX(:, 2) - a(2) * RX(:, 1)];

```

The derivative of a rotation about a fixed axis with respect to its angle is the axis crossed with the rotated point.

### 8. Axis Derivatives

*Lines 55–70*

```matlab
    % Axis tangent steps: differentiate Rodrigues' formula in the tangent
    % direction t (the axis moves by exactly t at first order)
    [t1, t2] = geom.axis_tangent(a);
    tangents = [t1(:), t2(:)];
    c  = cos(theta);
    s  = sin(theta);
    aX = Xo * a;
    dY_daxis = cell(1, 2);
    for i = 1:2
        t   = tangents(:, i);
        txX = [t(2) * Xo(:, 3) - t(3) * Xo(:, 2), ...
               t(3) * Xo(:, 1) - t(1) * Xo(:, 3), ...
               t(1) * Xo(:, 2) - t(2) * Xo(:, 1)];
        dY_daxis{i} = s .* txX + (1 - c) .* (aX * t' + (Xo * t) * a');
    end

```

For each tangent direction t of the axis, the derivative of Rodrigues' formula: `sin θ (t × X) + (1 − cos θ)((a·X) t + (t·X) a)`.

### 9. Landmark Derivatives

*Lines 71–73*

```matlab
    % Landmark coordinates: dY/dX = R, one column of R per coordinate
    R_col = {[R.r11, R.r21, R.r31], [R.r12, R.r22, R.r32], [R.r13, R.r23, R.r33]};

```

Column d of the rotation is how Y moves when coordinate d of X moves.

### 10. Assemble Per Residual Type

*Lines 74–85*

```matlab
    % ----- Combine: -G * dY for every residual type and parameter -----
    % Residual types: normal rows (2i-1), tangent rows (2i), depth rows
    % (at the end, only where the hinge is active)
    obs        = (1:M)';
    G_all      = {G_n, G_t, G_d};
    row_all    = {2 * obs - 1, 2 * obs, prob.n_img + prob.n_prior + obs};
    select_all = {true(M, 1), true(M, 1), ~valid};

    rows = {};
    cols = {};
    vals = {};

```

Residual rows are 2i − 1 (normal), 2i (tangent) and the depth rows at the end; depth rows exist only where the hinge is active.

### 11. Loop Over The Three Types

*Lines 86–98*

```matlab
    for q = 1:3
        sel = select_all{q};
        if ~any(sel)
            continue;
        end
        G   = G_all{q}(sel, :);
        rq  = row_all{q}(sel);
        n   = numel(rq);
        tau = prob.tau(sel);
        B   = prob.b_val(sel, :);
        bI  = prob.b_idx(sel, :);
        ids = prob.ids(sel);

```

Select the rows of this type with their times, basis weights and knot indices.

### 12. Angle Sensitivity

*Lines 99–101*

```matlab
        % Residual sensitivity to the rotation angle, shared by omega and k
        g_theta = -sum(G .* dY_dtheta(sel, :), 2);

```

`g_theta = −G·∂Y/∂θ` is shared by the rate (through τ) and the angular coefficients (through their basis weights).

### 13. Axis Columns

*Lines 102–108*

```matlab
        % Axis tangent parameters (global indices 1, 2)
        for i = 1:2
            rows{end+1} = rq;                                           %#ok<AGROW>
            cols{end+1} = repmat(i, n, 1);                              %#ok<AGROW>
            vals{end+1} = -sum(G .* dY_daxis{i}(sel, :), 2);            %#ok<AGROW>
        end

```

`−G·∂Y/∂a` for the two tangents.

### 14. Rate Column

*Lines 109–113*

```matlab
        % omega (global index 3)
        rows{end+1} = rq;                                               %#ok<AGROW>
        cols{end+1} = repmat(3, n, 1);                                  %#ok<AGROW>
        vals{end+1} = g_theta .* tau;                                   %#ok<AGROW>

```

`g_theta·τ`.

### 15. Centre, Drift And Landmark Columns

*Lines 114–133*

```matlab
        for d = 1:3
            % cx, cy (global indices 4, 5)
            if d < 3
                rows{end+1} = rq;                                       %#ok<AGROW>
                cols{end+1} = repmat(3 + d, n, 1);                      %#ok<AGROW>
                vals{end+1} = -G(:, d);                                 %#ok<AGROW>
            end

            % Vx, Vy, Vz (global indices 6-8)
            rows{end+1} = rq;                                           %#ok<AGROW>
            cols{end+1} = repmat(5 + d, n, 1);                          %#ok<AGROW>
            vals{end+1} = -G(:, d) .* tau;                              %#ok<AGROW>

            % This observation's landmark, coordinate d
            Rd = R_col{d}(sel, :);
            rows{end+1} = rq;                                           %#ok<AGROW>
            cols{end+1} = prob.n_traj + 3 * (ids - 1) + d;              %#ok<AGROW>
            vals{end+1} = -sum(G .* Rd, 2);                             %#ok<AGROW>
        end

```

For each axis d: the centre (x and y only) moves Y directly (`−G_d`), the drift moves it by τ (`−G_d·τ`), and the landmark's coordinate d by `−G·R_d`.

### 16. Spline Columns

*Lines 134–146*

```matlab
        % The four spline coefficients active at each observation
        for b = 1:4
            rows{end+1} = rq;                                           %#ok<AGROW>
            cols{end+1} = 8 + bI(:, b);                                 %#ok<AGROW>
            vals{end+1} = g_theta .* B(:, b);                           %#ok<AGROW>
            for d = 1:3
                rows{end+1} = rq;                                       %#ok<AGROW>
                cols{end+1} = 8 + K + 3 * (bI(:, b) - 1) + d;           %#ok<AGROW>
                vals{end+1} = -G(:, d) .* B(:, b);                      %#ok<AGROW>
            end
        end
    end

```

For each of the four active knots: the angular coefficient gets `g_theta·B_b`, the three translation coefficients `−G_d·B_b`.

### 17. Concatenate

*Lines 147–151*

```matlab
    rows = vertcat(rows{:});
    cols = vertcat(cols{:});
    vals = vertcat(vals{:});

end
```

Triplets as three columns.

## Calls

- [[adjust.observation_pose|adjust-observation_pose]]
- [[geom.apply_pose|geom-apply_pose]]
- [[geom.axis_tangent|geom-axis_tangent]]
## Called By

- [[adjust.jacobian|adjust-jacobian]]

---
*Generated by `documentation/_tools/make_docs.py` from `+adjust/image_jacobian.m` and `documentation/_src/adjust-image_jacobian.txt`.*
