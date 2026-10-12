# PoseFromEvents Wiki

Reconstruction of a spinning rigid target's point cloud from a single event camera, with the target's motion as a by-product. This wiki documents **every function of the pipeline line by line**, with the pipeline's own contributions boxed at the top of each page, plus the Event Studio front end and the deployable package.

Start with [[Pipeline Overview|Pipeline-Overview]] for the method end to end, or [[Novel Contributions|Novel-Contributions]] for what is new. Every function page quotes its code from the file; see [[How These Pages Are Made|How-These-Pages-Are-Made]].

## The Pipeline, In Order

| stage | page | what it does |
| --- | --- | --- |
| script | [[main|main]] | the stages, one after the other |
| parameters | [[config|config]] | every parameter, with its meaning |
| 1 · read | [[io.load_events|io-load_events]] · [[io.read_calibration|io-read_calibration]] | the recording and the intrinsics |
| 2 · undistort | [[geom.undistort_equidistant|geom-undistort_equidistant]] | every event into the pinhole image |
| 3 · normal flow | [[surface.compute|surface-compute]] · [[surface.fit_cells|surface-fit_cells]] | which events are edges, and how fast they move |
| 4 · 2-D tracks | [[track.track_events|track-track_events]] · [[track.track_chunks|track-track_chunks]] · [[track.build_observations|track-build_observations]] · [[track.flatten_observations|track-flatten_observations]] | edge fragments followed through time |
| 5 · initialisation | [[warm.init_tracks|warm-init_tracks]] | the motion from 48 s of tracks, with no map |
| 6 · map building | [[prog.reassociate|prog-reassociate]] · [[prog.locked_pass|prog-locked_pass]] · [[prog.step|prog-step]] | predict, claim, correct, promote, every 0.1 s |
| 7 · closure | [[prog.closure_vote|prog-closure_vote]] | the rate over all revolutions from summed votes |
| 8 · finish | [[prog.final_refinement|prog-final_refinement]] · [[prog.plane_filter|prog-plane_filter]] · [[prog.calibrate_scale|prog-calibrate_scale]] · [[prog.package_result|prog-package_result]] · [[io.export_result|io-export_result]] | refine, drop phantoms, scale, write |
| check | [[viz.inspect_reconstruction|viz-inspect_reconstruction]] | consistency checks and figures |

## Packages

- **+adjust**, the bundle adjuster: [[adjust.refine|adjust-refine]] · [[adjust.setup_problem|adjust-setup_problem]] · [[adjust.residuals|adjust-residuals]] · [[adjust.image_residuals|adjust-image_residuals]] · [[adjust.prior_residuals|adjust-prior_residuals]] · [[adjust.robust_cost|adjust-robust_cost]] · [[adjust.image_blocks|adjust-image_blocks]] · [[adjust.schur_setup|adjust-schur_setup]] · [[adjust.schur_solve|adjust-schur_solve]] · [[adjust.image_jacobian|adjust-image_jacobian]] · [[adjust.prior_jacobian|adjust-prior_jacobian]] · [[adjust.jacobian|adjust-jacobian]] · [[adjust.apply_step|adjust-apply_step]] · [[adjust.observation_pose|adjust-observation_pose]] · [[adjust.normal_residuals|adjust-normal_residuals]]
- **+prog**, the progressive map: [[prog.step|prog-step]] · [[prog.predict|prog-predict]] · [[prog.find_ambiguous|prog-find_ambiguous]] · [[prog.associate|prog-associate]] · [[prog.correct_motion|prog-correct_motion]] · [[prog.commit_observations|prog-commit_observations]] · [[prog.update_candidates|prog-update_candidates]] · [[prog.promote_candidates|prog-promote_candidates]] · [[prog.seed_candidates|prog-seed_candidates]] · [[prog.local_adjust|prog-local_adjust]] · [[prog.global_adjust|prog-global_adjust]] · [[prog.create_map|prog-create_map]] · [[prog.warp_events|prog-warp_events]] · [[prog.slice_events|prog-slice_events]] · [[prog.crossed|prog-crossed]] · [[prog.reassociate|prog-reassociate]] · [[prog.locked_pass|prog-locked_pass]] · [[prog.closure_vote|prog-closure_vote]] · [[prog.final_refinement|prog-final_refinement]] · [[prog.plane_filter|prog-plane_filter]] · [[prog.calibrate_scale|prog-calibrate_scale]] · [[prog.package_result|prog-package_result]]
- **+traj**, the motion model: [[traj.create_trajectory|traj-create_trajectory]] · [[traj.pose|traj-pose]] · [[traj.angle|traj-angle]] · [[traj.translation|traj-translation]] · [[traj.spline_basis|traj-spline_basis]] · [[traj.spline_eval|traj-spline_eval]] · [[traj.spline_active|traj-spline_active]] · [[traj.select_free_parameters|traj-select_free_parameters]] · [[traj.increment_trajectory|traj-increment_trajectory]] · [[traj.extrapolate|traj-extrapolate]] · [[traj.rate_deg_s|traj-rate_deg_s]] · [[traj.sample_refined_trajectory|traj-sample_refined_trajectory]]
- **+geom**, geometry: [[geom.project|geom-project]] · [[geom.apply_pose|geom-apply_pose]] · [[geom.rodrigues|geom-rodrigues]] · [[geom.axis_tangent|geom-axis_tangent]] · [[geom.triangulate|geom-triangulate]] · [[geom.undistort_equidistant|geom-undistort_equidistant]] · [[geom.select|geom-select]] · [[geom.unit_rows|geom-unit_rows]]
- **+surface**: [[surface.compute|surface-compute]] · [[surface.fit_cells|surface-fit_cells]] · [[surface.compute_baseline|surface-compute_baseline]]
- **+track**: [[track.track_events|track-track_events]] · [[track.track_chunks|track-track_chunks]] · [[track.build_observations|track-build_observations]] · [[track.flatten_observations|track-flatten_observations]] · [[track.find_slice_starts|track-find_slice_starts]]
- **+warm**: [[warm.init_tracks|warm-init_tracks]]
- **+io**: [[io.load_events|io-load_events]] · [[io.read_calibration|io-read_calibration]] · [[io.export_result|io-export_result]] · [[io.write_ply|io-write_ply]]
- **+viz**: [[viz.inspect_reconstruction|viz-inspect_reconstruction]]

## Around The Pipeline

- [[Event Studio|Event-Studio]]: the web front end (and its [[MATLAB side|Event-Studio-MATLAB-Side]] and [[server|Event-Studio-Server]])
- [[Deployable Package|Deployable-Package]]: the pipeline as one package and a compiled standalone
- [[Running On A Jetson|Running-On-A-Jetson]]: what it takes to run without MATLAB
- [[Results To Date|Results-To-Date]]: the numbers on the ROT-NOM recording
- [[Glossary|Glossary]]
