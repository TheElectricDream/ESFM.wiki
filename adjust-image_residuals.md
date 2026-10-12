# adjust.image_residuals

*File `+adjust/image_residuals.m` · 59 lines · package `+adjust`*

| 🔬 **Novel In This Pipeline** |
| --- |
| Edge-aligned residuals. A point feature gives a 2-D error; an edge fragment only locates the point across the edge. The residual is therefore the pixel error projected on the edge normal (weight 1) and on the tangent (weight 0.15), so the adjuster trusts what the event camera measures and is only gently guided along the edge. The depth hinge follows Parameshwara et al. (DiffPoseNet, CVPR 2022). |

## What It Does

The pixel error of every observation, split across and along its edge, plus a penalty for landmarks that come closer than the minimum depth. The projection freezes the depth at that minimum so the image residual stays bounded and continuous, and the separate hinge row grows with the violation.

## Line By Line

Every line of the file, in order. The code is quoted from the file itself.

### 1. Signature And Help

*Lines 1–27*

```matlab
function [r_img, r_depth, Y, bad] = image_residuals(prob, tr, X)
    %   This function is used to calculate the whitened image residuals for
    %   every observation. Basically, this code calculates the error in
    %   pixels between where a landmark was seen and where the current
    %   motion model and structure PREDICT it should be - note that it is
    %   also split into components across the edge (normal) and along the
    %   edge (tangent) so that we can weight the tangent properly. Both
    %   components are divided by pixel noise. If an observation is closer
    %   than the minimum depth, a cheirality penalty is applied. The
    %   projection uses the depth frozen at a limit we set, and then a
    %   seperate residual grows with the vollation. This makes the cost
    %   continuous at the limit.
    %
    %   Inputs:
    %       PROB -> Struct, as defined in 'adjust.setup_problem'
    %       TR -> Struct, the trajectory we are evaluating
    %       X -> [N, 3], the landmark coordinates we are evaluating
    %
    %   Outputs:
    %       R_IMG -> [3M, 1], contains the whitened residuals in the format
    %           [normal_1; tangent_1; normal_2; tangent_2; ...]
    %       R_DEPTH -> [M, 1], whitened depth violations, which are zero
    %           for valid observations
    %       Y -> [M, 3], the landmarks seen from the camera frame
    %       BAD -> [M, 1], logical vector, tracks any observations that are
    %           BELOW the minimum depth

```

The help explains the across/along split and the depth hinge.

### 2. Camera-Frame Points

*Lines 28–32*

```matlab
    % First we calculate the pose for all of the observations and then move
    % the observations landmarks into the camera frame
    [R, T, theta] = adjust.observation_pose(prob, tr);
    Y      = geom.apply_pose(R, T, X(prob.ids, :));

```

[[adjust.observation_pose|adjust-observation_pose]] gives the pose at every observation's time; [[geom.apply_pose|geom-apply_pose]] moves each observation's landmark into the camera frame.

### 3. Depth Flags

*Lines 33–35*

```matlab
    % Next we flag observations that are past the depth limit
    bad    = Y(:, 3) < prob.min_depth;

```

Which points are closer than `min_depth`.

### 4. Clamp The Depth

*Lines 36–41*

```matlab
    % Now we clamp the depth values to the limit for the projection, so
    % that above the limit nothing changes but below the limit the image
    % residuals remain continuous and bounded - thus they have an exactly
    % zero derivative with respect to depth
    z = max(Y(:,3), prob.min_depth);

```

Depths below the limit are replaced by the limit for the projection, so the image residual has exactly zero derivative with respect to depth there and cannot blow up.

### 5. Project

*Lines 42–44*

```matlab
    % We apply the ideal pinhole projection
    pr = prob.cam.focal .* Y(:, 1:2) ./ z+prob.cam.principal;

```

`f·Y/Z + c` with the clamped depth.

### 6. Across And Along

*Lines 45–50*

```matlab
    % Compute the residuals (pixel error), making sure we keep the normals
    % and tangents split
    dd = prob.uv - pr;
    rn = sum(prob.wn .* dd, 2);
    rt = sum(prob.wt .* dd, 2);

```

The pixel difference projected on the weighted normal and tangent directions.

### 7. Interleave

*Lines 51–53*

```matlab
    % Whiten image residuals and apply the depth-violation penalty
    r_img = reshape([rn rt]', [], 1);
    
```

Normal and tangent rows alternate per observation.

### 8. Depth Hinge

*Lines 54–59*

```matlab
    % Finally we apply the cheirality penalty, so that we have zero when
    % valid, and then linear growth with violations (Parameshwara et al.,
    % DiffPoseNet, CVPR 2022)
    r_depth = prob.depth_weight * max(0, prob.min_depth - Y(:,3));

end
```

Zero for valid depths, growing linearly with the violation for points that crossed the limit.

## Calls

- [[adjust.observation_pose|adjust-observation_pose]]
- [[geom.apply_pose|geom-apply_pose]]
## Called By

- [[adjust.residuals|adjust-residuals]]

---
*Generated by `documentation/_tools/make_docs.py` from `+adjust/image_residuals.m` and `documentation/_src/adjust-image_residuals.txt`.*
