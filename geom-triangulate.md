# geom.triangulate

*File `+geom/triangulate.m` · 142 lines · package `+geom`*

| 🔬 **Novel In This Pipeline** |
| --- |
| Edge-aware triangulation. An event camera sees edges, not corners: an observation says where the edge is across its normal, almost nothing along it. The two DLT equations of each observation are rotated into the edge's normal and tangent directions and the tangent equation is multiplied by a small weight (`cfg.adjust.tangent_weight`, 0.15), so the solution is pinned by the well-measured direction and only gently by the other. |

## What It Does

Finds the 3-D position of every landmark from its 2-D observations and the camera pose at each observation time, by linear least squares (the direct linear transform). It is the pipeline's starting point for a landmark before the non-linear adjustment refines it. The twist for an event camera is that an edge observation only locates the point across the edge, so the equation along the edge is down-weighted.

## The Idea In Equations

With normalised coordinates `m = (u − c)/f` and the pose `Y = R·X + T`, the pinhole projection gives two linear equations in X per observation: `(mₓ R₃ − R₁)·X = T₁ − mₓ T₃` and `(m_y R₃ − R₂)·X = T₂ − m_y T₃`, where Rᵢ is row i of R. Stacking the equations of all observations of one landmark and solving `AᵀA X = Aᵀb` gives the least-squares point.

## Line By Line

Every line of the file, in order. The code is quoted from the file itself.

### 1. Signature And Help

*Lines 1–29*

```matlab
function [xobj, cov] = triangulate(R, T, ii, uv, n, npts, eps_w, cam)
    %   This function is a straightforward implementation of DLT algorithm
    %   with a slight modification. In brief, the code takes the 2D pixel
    %   locations of landmarks (features) and triangulates them to find
    %   their 3D location. To do so, it takes in where the camera was
    %   located (T) and how it was rotated (R) and a list of 2D pixel
    %   locations (UV) which are landmarks. A landmark is a distinct
    %   physical point in the real world (such as a table corner). The
    %   algorithm draws a ray from the camera center through the 2D pixel
    %   out into the 3D world and finds where different rays intersect.
    %   That intersection point is the 3D location of the feature.
    %
    %   Inputs:
    %       R -> Struct, fields r11 to r33 of size [M, 1] representing R
    %       T -> [M, 3], translation of the object origin, camera frame
    %       II -> [M, 1], landmark index of each observed point
    %       UV -> [M, 2], observed pixel locations [px]
    %       N -> [M, 2], unit edge normal at each observation
    %       NPTS -> Scalar, number of features/landmarks
    %       EPS_W -> Scalar, weight of the tangential row 
    %       CAM -> Struct, camera model with focal and principal lengths
    %
    %   Outputs:
    %       XOBJ -> [NPTS, 3], 3D coordinates for the landmarks in object
    %       frame
    %       COV -> [NPTS, 3, 3], covariance of each feature but scaled
    %       using residual variance - the biggest eigenvalue is used to
    %       assess confidence

```

Per-observation poses, landmark ids, pixel positions and edge normals, the number of landmarks, the tangent weight and the camera. Returns the points and optionally their covariances.

### 2. The Projection Equation

*Lines 30–32*

```matlab
    % A reminder about theory here: the standard projection equation for a
    % pinhole camera is x = K(RX+T). 

```

The comment recalls `x = K(RX + T)`; the code works in normalised coordinates so K is removed first.

### 3. Normalised Coordinates

*Lines 33–38*

```matlab
    % First, we reverse the focal-length scaling and principal-point offset
    % This produces an [M, 2] array containing mX and mY
    m  = (uv - cam.principal) ./ cam.focal;
    mX = m(:, 1);
    mY = m(:, 2);

```

Undo the principal point and the focal lengths, giving `mX`, `mY` per observation.

### 4. First DLT Row

*Lines 39–46*

```matlab
    % Now we generated the equations that we can use to solve for the pixel
    % locations -- we have two linear equations for three unknown
    % coordinates, so one single observation results in a ray of possible
    % solutions
    A1 = [mX.*R.r31 - R.r11, ...
          mX.*R.r32 - R.r12, ...
          mX.*R.r33 - R.r13];

```

`A1` is the coefficient row of the first equation for every observation: `mX·R₃ − R₁`, built from the rotation columns.

### 5. Second DLT Row

*Lines 47–50*

```matlab
    A2 = [mY.*R.r31 - R.r21, ...
          mY.*R.r32 - R.r22, ...
          mY.*R.r33 - R.r23];

```

The same for the second image coordinate: `mY·R₃ − R₂`.

### 6. Right-Hand Sides

*Lines 51–53*

```matlab
    b1 = T(:,1) - mX.*T(:,3);
    b2 = T(:,2) - mY.*T(:,3); 
    
```

The translation terms that go with the two rows.

### 7. Accumulators

*Lines 54–58*

```matlab
    % Let's define some empty cells and arrays for speed, we will store the
    % linear equations in them
    AtA     = zeros(npts, 3, 3); 
    Atb     = zeros(npts, 3); 

```

`AtA` holds a 3×3 normal matrix per landmark and `Atb` a 3-vector, both filled by summing over the landmark's observations.

### 8. Why Rotate The Equations

*Lines 59–64*

```matlab
    % Now, an edge will give a strong position constraint across the edge
    % compared to along the edge -- so we need to change the direction in
    % which the image error is penalized.
    nX = n(:,1);
    nY = n(:,2);

```

The comment explains the edge problem: across the edge the measurement is good, along it weak.

### 9. The Tangent Direction

*Lines 65–69*

```matlab
    % We already have the normal define by 'n' but we also need to define
    % the tangential -- just rotate the normal vector by 90 degrees
    R_tangent   = [cosd(90), -sind(90); sind(90), cosd(90)];
    tangent = n * R_tangent';

```

The tangent is the normal rotated by 90°; the rotation matrix is written out with `cosd` and `sind` for clarity.

### 10. The Across-Edge Equation

*Lines 70–73*

```matlab
    % Calculate the NORMAL direction equations - weighted normally
    A_norm  = 1.0 * (nX .* A1 + nY .* A2);
    b_norm  = 1.0 * (nX .* b1 + nY .* b2);

```

Combining the two rows with the normal's components gives the equation that measures position across the edge; weight 1.

### 11. The Along-Edge Equation

*Lines 74–77*

```matlab
    % Calculate the TANGENTIAL direction equations - weighted lower
    A_tang = eps_w * (tangent(:,1) .* A1 + tangent(:,2) .* A2);
    b_tang = eps_w * (tangent(:,1) .* b1 + tangent(:,2) .* b2);

```

The combination with the tangent measures position along the edge, multiplied by the small weight `eps_w`.

### 12. Both Equations In Cells

*Lines 78–82*

```matlab
    % Store the equations in the respective cells (rhs is
    % 'right-hand-side')
    rows = {A_norm, A_tang};
    rhs  = {b_norm, b_tang};

```

Kept together for the residual computation at the end.

### 13. Build The Normal Equations

*Lines 83–91*

```matlab
    % Now we loop through all the 3D coordinates (X, Y, Z) and calculate
    % the two sides of the DLT equation (A^T Ax = A^T b). Note that this
    % code is pretty weird and is hard to wrap my brain around. Basically, 
    % the array 'ii' contains the list of IDs for each observation. If we
    % had 3 features but 6 observations, 'ii' might be [1 3 3 2 1 2]. The
    % 'accumarray' function takes whatever you put into 'values' and runs
    % that for each ID
    for cRHS = 1:3
        
```

For each coordinate the products of the equation coefficients are summed per landmark with `accumarray` (the comment explains how `ii` groups rows by landmark). This is `AᵀA` and `Aᵀb` for every landmark in one pass, without a loop over landmarks.

### 14. The Right-Hand Side

*Lines 92–97*

```matlab
        % Combine the NORMAL and TANGENTIAL equations for the RHS of the
        % equation
        Atb(:, cRHS) = Atb(:, cRHS) ...
            + accumarray(ii, A_norm(:, cRHS) .* b_norm, [npts 1]) ...
            + accumarray(ii, A_tang(:, cRHS) .* b_tang, [npts 1]); 

```

Sum over the landmark's observations of coefficient × right-hand side, for the normal and the tangent equations.

### 15. The Normal Matrix

*Lines 98–109*

```matlab
        for cLHS = 1:3
            
            % Combine the NORMAL and TANGENTIAL equations for the LHS of
            % the equation
            AtA(:, cRHS, cLHS) = AtA(:, cRHS, cLHS)...
                + accumarray(ii, A_norm(:, cRHS) .* A_norm(:, cLHS), [npts 1]) ...
                + accumarray(ii, A_tang(:, cRHS) .* A_tang(:, cLHS), [npts 1]); 

        end

    end
    
```

Likewise the 3×3 sums of coefficient products.

### 16. Solve Each 3×3 System

*Lines 110–112*

```matlab
    % Initialize the solution vector X
    xobj = zeros(npts, 3);
   
```

One tiny linear solve per landmark; the `1e-9·I` keeps a landmark seen from one direction only (singular system) from crashing the solve.

### 17. The Loop Over Landmarks

*Lines 113–118*

```matlab
    % Loop through all points and solve Ax=b to find 'x' -- the 1e-9 *
    % eye(3,3) is intended to prevent dividing by zero
    for i = 1:npts
        xobj(i, :) = ((squeeze(AtA(i, :, :)) + 1e-9 * eye(3)) \ Atb(i, :)')';
    end
    
```

`squeeze` turns the stored 1×3×3 page into a 3×3 matrix for the backslash solve.

### 18. Optional Covariance

*Lines 119–121*

```matlab
    % Calculate the residuals and covariance
    if nargout > 1

```

Only when the caller asks for the second output.

### 19. Residuals

*Lines 122–127*

```matlab
        % Calculate the residuals by taking the 'x' solution and
        % calculating Ax-b -- if the 'x' is correct then the residuals
        % should be close to zero
        res = [sum(rows{1} .* xobj(ii, :), 2) - rhs{1}; 
               sum(rows{2} .* xobj(ii, :), 2) - rhs{2}];

```

`Ax − b` for both equation sets, with the solved point of each observation's landmark.

### 20. Residual Variance

*Lines 128–132*

```matlab
        % Calculate the variance by taking the average squared error across
        % all observations and dividing by the 'degrees of freedom', which
        % is # of equations minus # of unknown 3D variables
        variance = (res' * res) / max(numel(res) - 3 * npts, 1);
        
```

Mean squared residual divided by the degrees of freedom (equations minus the three unknowns per landmark).

### 21. Covariance

*Lines 133–142*

```matlab
        % Finally, calculate the covariance, which is defined as
        % sigma^2 * inv(A^T A)
        cov = zeros(npts, 3, 3);
        for i = 1:npts
            cov(i, :, :) = variance * inv(squeeze(AtA(i, :, :))...
                + 1e-9 * eye(3)); %#ok<MINV>
        end
    end

end
```

`σ²·(AᵀA)⁻¹` per landmark; its largest eigenvalue says how uncertain the point is.

## Called By

- [[prog.promote_candidates|prog-promote_candidates]]
- [[prog.reassociate|prog-reassociate]]
- [[warm.init_tracks|warm-init_tracks]]

---
*Generated by `documentation/_tools/make_docs.py` from `+geom/triangulate.m` and `documentation/_src/geom-triangulate.txt`.*
