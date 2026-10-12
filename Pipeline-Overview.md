# Pipeline Overview

The pipeline reconstructs the point cloud of a rigid target spinning in front of a stationary event camera, offline, from the events alone. The motion of the target is estimated on the way but is a nuisance parameter: the deliverable is the cloud. On the ROT-NOM recording (6°/s spin, 125 s, 20 million events) it takes about three minutes in MATLAB and produces about 700 landmarks within 13 mm of the CAD model (median), see [[Results To Date|Results-To-Date]].

```mermaid
flowchart LR
  A[events HDF5] --> B[undistort]
  B --> C[normal flow<br/>surface.compute]
  C --> D[2-D tracks<br/>track.track_events]
  D --> E[initialisation 48 s<br/>warm.init_tracks]
  E --> F[re-association ×2<br/>prog.reassociate]
  F --> G[progressive loop<br/>prog.step every 0.1 s]
  G --> H[closure vote<br/>prog.closure_vote]
  H --> I[re-association over the recording]
  I --> J[final refinement<br/>prog.final_refinement]
  J --> K[phantom filter<br/>prog.plane_filter]
  K --> L[cloud, poses, tables]
```

## The Data

An event is one pixel reporting a brightness change at one microsecond: `(t, x, y, polarity)`. The camera (iniVation DVXplorer Micro, 640 × 480) produces tens of thousands per second for a slowly spinning satellite model under lab lamps. Half of all raw events are background (lamps flickering on static edges, sensor noise) and never pass the front end.

## Stage By Stage

1. **Read and undistort.** [[io.load_events|io-load_events]] reads the time window of the recording; [[geom.undistort_equidistant|geom-undistort_equidistant]] moves every event into the ideal pinhole image, so everything downstream uses `u = f·X/Z + c`.

2. **Normal flow.** [[surface.compute|surface-compute]] fits a plane to the events of every 8 px × 8 px × 0.8 s box, on grids shifted by 4 px and half a window, and keeps for each event the flattest valid fit among its boxes ([[surface.fit_cells|surface-fit_cells]]). The plane's tilt is the speed of the edge across itself (normal flow); the plane's thinness, its time tilt and a motion-compensation test decide whether the event is a clean moving edge. About a third of the raw events survive, with a normal flow each.

3. **2-D tracks.** [[track.track_events|track-track_events]] cuts the accepted events into 0.1 s slices, warps each slice to its centre with the normal flow, and follows edge fragments with a Kalman filter that takes the events' centroid and their normal flow as measurements, claiming only events that move the fragment's way. Tracks live for about 5 s before they slide along their edge (the aperture problem), so the initialisation uses them in 10 s chunks ([[track.track_chunks|track-track_chunks]]).

4. **Initialisation.** [[warm.init_tracks|warm-init_tracks]] treats every chunked track of the first 48 s as one unknown 3-D point and solves the spin axis, the rate, the body centre, the drift, the spline corrections and all the points together from several starting rates, then runs blind rejection rounds that drop what the solution does not explain. 48 s covers more than half a turn, which is what makes the rate, the depth and the translation separable.

5. **Re-association.** [[prog.reassociate|prog-reassociate]] rebuilds the map under the initial motion with the motion held ([[prog.locked_pass|prog-locked_pass]]): landmarks that return after being hidden are claimed under their old ids. One global adjustment then refines motion and map together. Done twice.

6. **Progressive loop.** From the end of the initialisation window to the end of the recording, every 0.1 s slice goes through [[prog.step|prog-step]]: each landmark predicts its edge ([[prog.predict|prog-predict]]) and claims the events on it ([[prog.associate|prog-associate]]); the claims correct the recent motion ([[prog.correct_motion|prog-correct_motion]]) and a second claim pass follows; unclaimed events feed 2-D candidates ([[prog.update_candidates|prog-update_candidates]], [[prog.seed_candidates|prog-seed_candidates]]) that become landmarks once they were tracked over enough turn ([[prog.promote_candidates|prog-promote_candidates]]). Local adjustments every second and global ones when the map has grown by a quarter keep everything consistent ([[prog.local_adjust|prog-local_adjust]], [[prog.global_adjust|prog-global_adjust]]).

7. **Closure.** Because every correspondence in the loop is conditioned on the motion estimate, a slightly slow rate produces a self-consistent map that drifts. [[prog.closure_vote|prog-closure_vote]] projects the landmarks hidden for a while under rate scales from −10 % to +10 % and counts, summed over the whole recording, how many find their events again; the winning scale corrects the rotation history, the map is rebuilt under it, and a verification vote repeats the step once if needed.

8. **Finish.** [[prog.final_refinement|prog-final_refinement]] refines everything, drops landmarks that reproject badly, and refines again; [[prog.calibrate_scale|prog-calibrate_scale]] fits the metric scale to the known panel span; [[prog.plane_filter|prog-plane_filter]] drops landmarks off the local surface (lamp reflections in the panel glass); [[prog.package_result|prog-package_result]] and [[io.export_result|io-export_result]] write the cloud, the poses and the tables.

## The Motion Model

[[traj.create_trajectory|traj-create_trajectory]]: a fixed spin axis `a`, a mean rate `ω`, the body centre `[c, 1]` at unit range (which sets the model's scale), a constant drift `V`, and two cubic B-splines with 1 s knots for the angle and the translation corrections. The pose at time t is `X_camera = R(a, θ(t))·X_object + T(t)`.

## The Adjuster

[[adjust.refine|adjust-refine]] minimises a Cauchy robust loss on edge-aligned pixel residuals ([[adjust.image_residuals|adjust-image_residuals]]) plus the motion priors ([[adjust.prior_residuals|adjust-prior_residuals]]) with Levenberg–Marquardt. The step is solved by a Schur complement on dense blocks ([[adjust.schur_setup|adjust-schur_setup]], [[adjust.schur_solve|adjust-schur_solve]]). Every joint estimate in the pipeline is one call of this function with a different choice of what is free.

## Where The Parameters Live

[[config|config]] holds every number, grouped by stage, with its meaning and what happened when it was changed. Event Studio shows them per step.
