# adjust.refine

*File `+adjust/refine.m` · 136 lines · package `+adjust`*

| 🔬 **Novel In This Pipeline** |
| --- |
| One adjuster, two solvers, a safe accept rule. The cost is a Cauchy robust loss on edge-aligned pixel residuals plus the motion priors; the step is solved either through the full sparse normal equations or, by default, through the Schur complement on dense blocks ([[adjust.schur_setup|adjust-schur_setup]], [[adjust.schur_solve|adjust-schur_solve]]: no sparse matrices, 6× faster, the same step to rounding). A trial step is only accepted when the true robust cost decreases, which makes any approximation in the linearisation safe, and since 2026-10-11 the loop stops once the relative cost decrease stays below `cost_tol` on two consecutive accepted steps, so the iteration budgets are ceilings rather than counts. |

## What It Does

The pipeline's bundle adjuster. Given a trajectory, a set of landmarks and their observations, it moves the chosen motion parameters and landmarks to minimise the robust reprojection cost plus the priors, with Levenberg–Marquardt. Every joint estimate in the pipeline (initialisation, in-loop corrections, local and global adjustments, closure passes, final refinement) is one call of this function with a different choice of what is free.

## The Idea In Equations

Minimise `C(θ) = Σᵢ c² log(1 + rᵢ²/c²) + Σ_prior rₖ²` over the free parameters θ. Each LM iteration solves `(JᵀWJ + λD) d = −JᵀWr` with W the Cauchy reweighting `1/(1 + r²/c²)` on the image rows and D = diag(JᵀWJ) (Marquardt scaling), tries θ + d, keeps it if C fell (λ ← λ/3) and otherwise raises λ (λ ← 4λ) and tries again, up to six attempts.

## Line By Line

Every line of the file, in order. The code is quoted from the file itself.

### 1. Signature And Help

*Lines 1–25*

```matlab
function [tr, X, info] = refine(tr, X, observations, free_parameters, ...
    free_landmarks, max_iterations, cam, acfg)
    %   This function jointly refines the selected motion parameters and
    %   landmark coordinates by minimizing the robust reprojection cost
    %   plus priors with Levenberg-Marquardt. Parameters and landmarks
    %   that are not free still contribute residuals but do not move.
    %
    %   Inputs:
    %       TR -> Struct from traj.create_trajectory, initial estimate
    %       X -> [N, 3], initial landmark coordinates
    %       OBSERVATIONS -> [M, 6], rows [time_s, landmark_id, u, v, nx, ny]
    %       FREE_PARAMETERS -> [P, 1], trajectory indices from
    %              traj.select_free_parameters
    %       FREE_LANDMARKS -> [L, 1], indices of landmarks allowed to move
    %       MAX_ITERATIONS -> Scalar, maximum number of LM iterations
    %       CAM -> Struct, camera model with focal and principal
    %       ACFG -> Struct, adjuster parameters (cfg.adjust)
    %
    %   Outputs:
    %       TR -> Struct, refined trajectory
    %       X -> [N, 3], refined landmark coordinates
    %       INFO -> Struct, final cost, normal-residual RMS [px], number
    %              of accepted steps, number of active depth hinges, the
    %              iterations run and the cost after each of them
    
```

Trajectory, landmarks, observations, the free motion indices (from [[traj.select_free_parameters|traj-select_free_parameters]]), the free landmark indices, an iteration ceiling, the camera and the adjuster settings. Returns the refined trajectory and landmarks and diagnostics.

### 2. Diagnostics Start Empty

*Lines 26–28*

```matlab
    info = struct('cost', NaN, 'rms', NaN, 'accepted_steps', 0, 'active_hinges', NaN, ...
                  'iterations', 0, 'cost_trace', zeros(0, 1));
    
```

Cost, normal RMS, accepted steps, active depth hinges, iterations run and the cost after each.

### 3. Build The Problem Once

*Lines 29–35*

```matlab
    % Everything that stays constant for this call
    prob = adjust.setup_problem(tr, X, observations, free_parameters, ...
        free_landmarks, cam, acfg);
    if prob.empty
        return;
    end
    
```

[[adjust.setup_problem|adjust-setup_problem]] precomputes everything that does not change during the iterations (unpacked observations, spline weights, column maps). An empty problem (nothing free or no rows) returns at once.

### 4. Starting Point

*Lines 36–41*

```matlab
    % Starting residuals and cost
    r       = adjust.residuals(prob, tr, X);
    cost    = adjust.robust_cost(prob, r);
    damping = acfg.damping0;

    %-----%
```

The residual vector and the robust cost at the input estimate, and the initial damping.

### 5. Solver Choice And Tolerance

*Lines 42–57*

```matlab
    % Solver and convergence settings (2026-10-11). 'schur' eliminates the
    % landmarks in 3x3 blocks and solves the dense motion system; 'sparse'
    % is the original full sparse solve. The budget MAX_ITERATIONS is a
    % ceiling: the loop also stops once the relative cost decrease has
    % stayed below cost_tol on cost_tol_streak consecutive accepted steps.
    use_schur = ~isfield(acfg, 'solver') || strcmp(acfg.solver, 'schur');
    cost_tol  = 0;
    streak_needed = inf;
    if isfield(acfg, 'cost_tol')
        cost_tol      = acfg.cost_tol;
        streak_needed = acfg.cost_tol_streak;
    end
    streak = 0;
    info.cost_trace = nan(max_iterations, 1);
    %-----%
    
```

`cfg.adjust.solver` picks the Schur path (default) or the sparse path; `cost_tol` and the streak length define convergence (absent fields disable the test, so older configurations still run every iteration).

### 6. One LM Iteration

*Lines 58–61*

```matlab
    for iteration = 1:max_iterations
        info.iterations = iteration;
        cost_before     = cost;
    
```

The cost before the step is kept for the convergence test.

### 7. Cauchy Weights

*Lines 62–68*

```matlab
        % Reweight: the Cauchy loss enters as a per-row weight
        % 1 / (1 + r^2/c^2) on the image rows, so the weighted
        % least-squares gradient equals the robust cost's gradient
        sw = ones(prob.n_res, 1);
        sw(1:prob.n_img) = 1 ./ sqrt(1 + r(1:prob.n_img).^2 / prob.cauchy_sq);

        %-----%
```

Each image residual gets weight `1/√(1 + r²/c²)` applied to its Jacobian row and residual; squared, this is the derivative weight of the Cauchy loss, so the weighted least-squares gradient equals the robust cost's gradient. Prior and depth rows keep weight 1.

### 8. Linearise

*Lines 69–80*

```matlab
        % Linearize at the current estimate. The row weights are applied
        % to the Jacobian values directly (no diagonal sparse product)
        if use_schur
            sch = adjust.schur_setup(prob, tr, X, r, sw);
        else
            J = adjust.jacobian(prob, tr, X, sw);
            H = J' * J;
            g = J' * (sw .* r);
            D = spdiags(max(diag(H), 1e-9), 0, prob.n_free, prob.n_free);
        end
        %-----%
    
```

Schur path: [[adjust.schur_setup|adjust-schur_setup]] forms the block normal equations once per iteration. Sparse path: the weighted sparse Jacobian from [[adjust.jacobian|adjust-jacobian]], then `H = JᵀJ`, the gradient and the Marquardt diagonal.

### 9. Damped Attempts

*Lines 81–85*

```matlab
        % Try steps with increasing damping until the TRUE robust cost
        % decreases -- this is what makes any Jacobian approximation safe
        accepted = false;
        for attempt = 1:acfg.max_attempts
            %-----%
```

Up to `max_attempts` solves with growing damping.

### 10. Solve For The Step

*Lines 86–92*

```matlab
            if use_schur
                d = adjust.schur_solve(sch, damping);
            else
                d = -(H + damping * D) \ g;
            end
            %-----%
    
```

Either the dense-block solve or the sparse backslash on `H + λD`.

### 11. Try The Step

*Lines 93–96*

```matlab
            [tr_trial, X_trial] = adjust.apply_step(prob, tr, X, d);
            r_trial    = adjust.residuals(prob, tr_trial, X_trial);
            cost_trial = adjust.robust_cost(prob, r_trial);
    
```

[[adjust.apply_step|adjust-apply_step]] applies the step; the residuals and the true robust cost are evaluated at the trial point.

### 12. Accept Or Raise Damping

*Lines 97–109*

```matlab
            if cost_trial < cost
                tr       = tr_trial;
                X        = X_trial;
                r        = r_trial;
                cost     = cost_trial;
                damping  = damping / acfg.damping_down;
                accepted = true;
                info.accepted_steps = info.accepted_steps + 1;
                break;
            end
    
            damping = damping * acfg.damping_up;
        end
```

A lower cost: keep the trial, reduce the damping, count the step, leave the attempt loop. Otherwise multiply the damping and try a shorter step.

### 13. Record And Stop Conditions

*Lines 110–117*

```matlab
        info.cost_trace(iteration) = cost;
    
        % Stop if no step helped, or the step has become negligible
        if ~accepted || norm(d) < acfg.step_tol
            break;
        end

        %-----%
```

The cost after the iteration is recorded; if no attempt helped, or the step is negligible, the loop ends.

### 14. Convergence Test

*Lines 118–128*

```matlab
        % Converged: the robust cost no longer decreases materially
        if (cost_before - cost) / max(cost_before, eps) < cost_tol
            streak = streak + 1;
        else
            streak = 0;
        end
        if streak >= streak_needed
            break;
        end
        %-----%
    end
```

The relative decrease of this iteration; below the tolerance for `cost_tol_streak` consecutive iterations means converged.

### 15. Summary

*Lines 129–136*

```matlab
    info.cost_trace = info.cost_trace(1:info.iterations);
    
    % Summary: RMS of the normal residuals [px]
    info.cost          = cost;
    info.rms           = sqrt(mean(r(1:2:prob.n_img).^2));
    info.active_hinges = nnz(r(prob.n_img + prob.n_prior + 1:end));

end
```

The trace is trimmed; the final cost, the RMS of the normal residuals (every other image row) and the number of active depth hinges are reported.

## Parameters It Reads

From [[config|config]], with the value there and its description:

| parameter | default | meaning |
| --- | --- | --- |
| `cfg.adjust.cost_tol` | `1e-6` | – |
| `cfg.adjust.cost_tol_streak` | `2` | – |
| `cfg.adjust.damping0` | `1e-3` | FIXED: standard Levenberg-Marquardt constants |
| `cfg.adjust.damping_down` | `3` | – |
| `cfg.adjust.damping_up` | `4` | – |
| `cfg.adjust.max_attempts` | `6` | – |
| `cfg.adjust.solver` | `'schur'` | – |
| `cfg.adjust.step_tol` | `1e-8` | – |
## Calls

- [[adjust.apply_step|adjust-apply_step]]
- [[adjust.jacobian|adjust-jacobian]]
- [[adjust.residuals|adjust-residuals]]
- [[adjust.robust_cost|adjust-robust_cost]]
- [[adjust.schur_setup|adjust-schur_setup]]
- [[adjust.schur_solve|adjust-schur_solve]]
- [[adjust.setup_problem|adjust-setup_problem]]
## Called By

- [[prog.correct_motion|prog-correct_motion]]
- [[prog.final_refinement|prog-final_refinement]]
- [[prog.global_adjust|prog-global_adjust]]
- [[prog.local_adjust|prog-local_adjust]]
- [[prog.locked_pass|prog-locked_pass]]
- [[prog.reassociate|prog-reassociate]]
- [[warm.init_tracks|warm-init_tracks]]

---
*Generated by `documentation/_tools/make_docs.py` from `+adjust/refine.m` and `documentation/_src/adjust-refine.txt`.*
