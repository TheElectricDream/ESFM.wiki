# geom.undistort_equidistant

*File `+geom/undistort_equidistant.m` · 53 lines · package `+geom`*

| ℹ️ **Standard Technique** |
| --- |
| This function implements a known method or plain bookkeeping; the novelty of the pipeline lies elsewhere. |

## What It Does

Converts raw pixel positions from the fisheye lens into the positions an ideal pinhole camera would have produced, using the equidistant (Kannala-Brandt) model `θ_d = θ(1 + k1 θ² + k2 θ⁴)`. The model cannot be inverted in closed form, so the true angle θ is found with a few Newton steps. Every event goes through this once, so the rest of the pipeline can use the pinhole projection.

## The Idea In Equations

In the equidistant model a ray at angle θ from the optical axis lands at normalised radius `r_d = θ_d = θ(1 + k1 θ² + k2 θ⁴)` from the principal point. A pinhole camera would put it at `r = tan θ`. Undistortion therefore finds θ from the measured `r_d`, then rescales the normalised coordinates by `tan θ / r_d`.

## Line By Line

Every line of the file, in order. The code is quoted from the file itself.

### 1. Signature And Help

*Lines 1–14*

```matlab
function [xy] = undistort_equidistant(xy_dist, cam)
    %   Uses the XML calibration parameters to undistort all of the event
    %   data -> a fisheye camera is assumed, and this function outputs the
    %   ideal pinhole image equivalent using Newton's method. The specific
    %   implementation here is based on the Kannala-Brandt fisheye model.
    %   This model uses: theta_d = theta*(1 + k1*theta^2 + k2*theta^4)
    %
    %   Inputs: 
    %       XY_DIST -> [N, 2], contains distorted pixel coordinates.
    %       CAM -> Struct, contains imported intrinsics.
    %
    %   Outputs:
    %       XY -> [N, 2], contains undistorted pixel coordinates.

```

Distorted pixels in, undistorted pixels out, with the camera struct's focal lengths, principal point and k1, k2.

### 2. Normalised Coordinates

*Lines 15–18*

```matlab
    % First step is to normalize the pixel coordinates
    xd = (xy_dist(:, 1) - cam.principal(1)) / cam.focal(1);
    yd = (xy_dist(:, 2) - cam.principal(2)) / cam.focal(2);
    
```

Subtracting the principal point and dividing by the focal lengths turns pixels into the normalised image plane, where the lens model is defined.

### 3. The Measured Radius

*Lines 19–21*

```matlab
    % Calculate the distorted radial distance on the normalized plane
    theta_d = sqrt(xd.^2 + yd.^2);

```

The distance of each normalised point from the optical axis; in this model it equals θ_d.

### 4. Start Newton From θ = θ_d

*Lines 22–24*

```matlab
    % Initial guess for undistorted radial distance
    theta = theta_d;
    
```

For a mild lens θ_d is close to θ, so it is a good starting point.

### 5. A Fixed Number Of Newton Steps

*Lines 25–28*

```matlab
    % Iterate; the model is a 5th order polynomial so we cannot simply
    % extract theta from the equation -- so we use numerical approximation
    for iter = 1:8

```

Eight iterations are more than enough for this lens (k1 is small); a fixed count keeps the code vectorised over all events.

### 6. θ²

*Lines 29–31*

```matlab
        % Calculate the square of the pinhole radial distance
        t2 = theta.^2;

```

Computed once per iteration because the polynomial uses θ² and θ⁴.

### 7. The Residual And Its Slope

*Lines 32–37*

```matlab
        % Calculate the function value and its derivative -- if f_val is 
        % zero, this means we have a value of theta that gives us the
        % original theta_d
        f_val = theta .* (1 + cam.k1 * t2 + cam.k2 * t2.^2) - theta_d;
        f_der = 1 + 3 * cam.k1 * t2 + 5 * cam.k2 * t2.^2;

```

`f_val` is how far the model evaluated at the current θ is from the measured θ_d; `f_der` is the derivative of the model with respect to θ. When `f_val` is zero, θ is the answer.

### 8. The Newton Update

*Lines 38–41*

```matlab
        % Apply Newton's method to iterate on theta
        theta = theta - f_val ./ f_der;
    end

```

θ ← θ − f/f′, for all events at once.

### 9. From Angle Back To The Pinhole Radius

*Lines 42–47*

```matlab
    % Now we need to reproject using a perfect pinhole model (nz is used to
    % ensure no non-zero divisors)
    scale       = ones(size(theta_d));
    nz          = theta_d > 1e-9;
    scale(nz)   = tan(theta(nz)) ./ theta_d(nz);

```

The pinhole radius is tan θ; `scale` is the factor that takes the distorted radius to it. Points at the very centre (θ_d ≈ 0) keep scale 1 to avoid 0/0.

### 10. Back To Pixels

*Lines 48–53*

```matlab
    % Finally we apply the scaling factor to the original intrinsics to get
    % the undistorted image
    xy = [cam.focal(1) * xd .* scale + cam.principal(1), ...
            cam.focal(2) * yd .* scale + cam.principal(2)];

end
```

The normalised coordinates are scaled and converted back with the same focal lengths and principal point, giving undistorted pixel positions.

## Called By

- [[main|main]]

---
*Generated by `documentation/_tools/make_docs.py` from `+geom/undistort_equidistant.m` and `documentation/_src/geom-undistort_equidistant.txt`.*
