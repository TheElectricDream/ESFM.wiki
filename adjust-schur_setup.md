# adjust.schur_setup

*File `+adjust/schur_setup.m` · 146 lines · package `+adjust`*

| 🔬 **Novel In This Pipeline** |
| --- |
| Segment-grouped assembly (2026-10-11). All rows of one spline segment share the same 24 motion columns, so the motion block is built from about 50 dense products (one per segment) instead of a 2.6-million-entry sparse product, and the coupling to the landmarks is a scatter per segment and axis through a 0/1 sparse selector. The whole setup takes about 50 ms at the initialisation's size where the sparse route took 200 ms, and nothing in it needs a sparse solver. |

## What It Does

Forms the normal equations in block form, once per LM iteration and independent of the damping: the dense motion block U, a 3×3 block per free landmark (V), the coupling blocks (W), the gradient and the diagonal Marquardt uses. The landmark centroid prior is one dense row over every parameter and is kept apart for a rank-one update in the solve.

## The Idea In Equations

With motion parameters m and landmark coordinates l, the Gauss–Newton system is `[U W; Wᵀ V] [dm; dl] = −[gm; gl]`, where U = Σ AᵢᵀAᵢ over image and prior rows, V = blockdiag(Vₖ) with Vₖ = Σᵢ∈ₖ BᵢᵀBᵢ, W = Σ AᵢᵀBᵢ scattered by landmark, A and B the motion and landmark blocks of each (weighted) row. The centroid row z adds z zᵀ to the whole matrix.

## Line By Line

Every line of the file, in order. The code is quoted from the file itself.

### 1. Signature And Help

*Lines 1–29*

```matlab
%-----%
function sch = schur_setup(prob, tr, X, r, sw)
    %   This function forms the normal equations of the robust adjustment
    %   in block form for adjust.schur_solve: the dense motion block U
    %   (image rows and the motion priors), one 3x3 block V_k per free
    %   landmark, the coupling blocks W_k, the gradient, and the diagonal
    %   that Marquardt's scaling uses. The landmark-centroid prior is one
    %   dense row z over all free parameters and is kept apart; the solve
    %   applies it as a rank-one update. Nothing here depends on the
    %   damping, so one setup serves every damped attempt of an iteration.
    %
    %   Inputs:
    %       PROB -> Struct from adjust.setup_problem
    %       TR -> Struct, trajectory at which to linearize
    %       X -> [N, 3], landmark coordinates at which to linearize
    %       R -> [n_res, 1], residuals at (TR, X)
    %       SW -> [n_res, 1], Cauchy row weights (1 on prior and depth rows)
    %
    %   Outputs:
    %       SCH -> Struct with fields
    %              n_m, n_l   free motion parameters, free landmarks
    %              U          [n_m, n_m], motion block of J' W^2 J
    %              V          [3, 3, n_l], landmark blocks
    %              W          [n_m, 3, n_l], motion-landmark coupling
    %              g          [n_m + 3 n_l, 1], J' W^2 r (centroid included)
    %              z, r_z     centroid row over the free parameters and
    %                         its residual
    %              diag_h     [n_m + 3 n_l, 1], diag(J' W^2 J), z.^2 included

```

Problem, linearisation point, residuals and Cauchy weights in; the block struct out.

### 2. Sizes

*Lines 30–33*

```matlab
    n_m = prob.n_free_motion;
    n_l = prob.n_free_landmarks;
    n_f = n_m + 3 * n_l;

```

Free motion parameters, free landmarks, total.

### 3. Weighted Blocks

*Lines 34–41*

```matlab
    % Image and depth rows as dense blocks, weighted by the Cauchy row
    % weights (W^2 enters as w on the Jacobian and w on the residual)
    [Am, Cm, Bl, lm, rid, seg] = adjust.image_blocks(prob, tr, X);
    w  = sw(rid);
    Am = Am .* w;
    Bl = Bl .* w;
    rw = r(rid) .* w;

```

[[adjust.image_blocks|adjust-image_blocks]] gives the blocks; the weight enters once on the Jacobian rows and once on the residual, which equals the `W²` of the normal equations.

### 4. Map To Solver Columns

*Lines 42–46*

```matlab
    % Frozen motion parameters (column 0) and frozen landmarks drop out
    Cf   = reshape(prob.param_to_col(Cm), size(Cm));
    slot = prob.lm_slot(lm);
    Bl(slot == 0, :) = 0;

```

Global columns become solver columns (0 = frozen); the landmark blocks of frozen landmarks are zeroed so they contribute nothing to V and W.

### 5. Containers

*Lines 47–52*

```matlab
    U  = zeros(n_m, n_m);
    gm = zeros(n_m, 1);
    W  = zeros(n_m, 3, n_l);
    V  = zeros(3, 3, n_l);
    gl = zeros(3, n_l);

```

U, the motion gradient, W as `n_m × 3 × n_l`, V as `3 × 3 × n_l`, the landmark gradient.

### 6. Group Rows By Segment

*Lines 53–60*

```matlab
    % Rows grouped by spline segment: every row of a segment has the same
    % 24 motion columns, so the segment's contribution to U is one dense
    % product, and its coupling to the landmarks one scatter per axis
    [~, ~, gi] = unique(seg);
    [~, ord]   = sort(gi);
    cnt   = accumarray(gi, 1);
    stop  = cumsum(cnt);
    start = stop - cnt + 1;
```

Rows are sorted by segment with `unique` and a cumulative count, so each segment's rows are one contiguous range.

### 7. One Segment

*Lines 61–72*

```matlab
    for j = 1:numel(cnt)
        rows = ord(start(j):stop(j));
        cj   = Cf(rows(1), :);
        keep = cj > 0;
        cj   = cj(keep);
        if isempty(cj)
            continue;
        end
        A = Am(rows, keep);
        U(cj, cj) = U(cj, cj) + A' * A;
        gm(cj)    = gm(cj) + A' * rw(rows);

```

The segment's rows, its 24 columns (the first row's, shared by all), the frozen ones dropped. `AᵀA` is added into U at those columns and `Aᵀr` into the gradient.

### 8. Coupling To The Landmarks

*Lines 73–85*

```matlab
        if n_l > 0
            sl  = slot(rows);
            use = sl > 0;
            if any(use)
                P = sparse(sl(use), find(use), 1, n_l, numel(rows));
                for c = 1:3
                    Tc = P * (A .* Bl(rows, c));
                    W(cj, c, :) = W(cj, c, :) + reshape(Tc', numel(cj), 1, n_l);
                end
            end
        end
    end

```

A sparse 0/1 selector `P` (landmark slot × row) scatters the products `Aᵢ·Bᵢ,c` into each landmark's coupling block, one axis c at a time.

### 9. V And The Landmark Gradient

*Lines 86–101*

```matlab
    % Landmark blocks and gradient, one accumulation per matrix entry
    if n_l > 0
        use = slot > 0;
        s   = slot(use);
        B   = Bl(use, :);
        rr  = rw(use);
        for a = 1:3
            gl(a, :) = accumarray(s, B(:, a) .* rr, [n_l, 1])';
            for b = a:3
                v = accumarray(s, B(:, a) .* B(:, b), [n_l, 1]);
                V(a, b, :) = reshape(v, 1, 1, n_l);
                V(b, a, :) = V(a, b, :);
            end
        end
    end

```

`accumarray` over the landmark slot gives each 3×3 block entry (symmetric, so only six) and the three gradient entries.

### 10. Motion Priors

*Lines 102–116*

```matlab
    % Prior rows: all but the centroid row touch motion parameters only
    [rp, cp, vp] = adjust.prior_jacobian(prob, tr, X);
    row_z = prob.n_img + prob.n_prior;
    isz   = rp == row_z;

    rpm = rp(~isz);
    cf  = prob.param_to_col(cp(~isz));
    vpm = vp(~isz);
    ok  = cf > 0;
    Jp  = sparse(rpm(ok) - prob.n_img, cf(ok), vpm(ok), prob.n_prior, n_m);
    r_p = r(prob.n_img + (1:prob.n_prior));
    r_p(end) = 0;
    U  = U + full(Jp' * Jp);
    gm = gm + Jp' * r_p;

```

The prior triplets without the centroid row form a small sparse matrix over the motion columns; `JpᵀJp` is added to U and `Jpᵀr` to the gradient. (A tiny sparse product on a thousand rows; it is not on the critical path.)

### 11. The Centroid Row

*Lines 117–135*

```matlab
    % Centroid row over the free parameters: axis tangents (global 1, 2)
    % and every free landmark coordinate
    z  = zeros(n_f, 1);
    cz = cp(isz);
    vz = vp(isz);
    is_motion = cz <= prob.n_traj;
    cfz = prob.param_to_col(cz(is_motion));
    vzm = vz(is_motion);
    okz = cfz > 0;
    z(cfz(okz)) = vzm(okz);
    lz  = cz(~is_motion) - prob.n_traj;
    vzl = vz(~is_motion);
    kz  = ceil(lz / 3);
    dz  = lz - 3 * (kz - 1);
    sz  = prob.lm_slot(kz);
    okl = sz > 0;
    z(n_m + 3 * (sz(okl) - 1) + dz(okl)) = vzl(okl);
    r_z = r(row_z);

```

Its entries are placed in a dense vector z over all solver columns: the axis tangents among the motion columns, and each free landmark's coordinates in its slot. Its residual is kept.

### 12. The Block Struct

*Lines 136–146*

```matlab
    sch.n_m    = n_m;
    sch.n_l    = n_l;
    sch.U      = U;
    sch.V      = V;
    sch.W      = W;
    sch.g      = [gm; gl(:)] + z * r_z;
    sch.z      = z;
    sch.r_z    = r_z;
    sch.diag_h = [diag(U); reshape([V(1, 1, :); V(2, 2, :); V(3, 3, :)], [], 1)] + z.^2;
end
%-----%
```

Sizes, blocks, the gradient including the centroid term `z·r_z`, the row and its residual, and the diagonal of the full matrix (including `z²`) for Marquardt's scaling.

## Calls

- [[adjust.image_blocks|adjust-image_blocks]]
- [[adjust.prior_jacobian|adjust-prior_jacobian]]
## Called By

- [[adjust.refine|adjust-refine]]

---
*Generated by `documentation/_tools/make_docs.py` from `+adjust/schur_setup.m` and `documentation/_src/adjust-schur_setup.txt`.*
