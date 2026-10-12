# Novel Contributions

What this pipeline does that the standard event-camera and structure-from-motion toolbox does not. Each item links to the page where the code is explained line by line, and each of those pages carries the same box at its top.

| contribution | where | why it matters |
| --- | --- | --- |
| **Overlapping plane-fit grids with best-of selection** | [[surface.compute|surface-compute]] | an edge on a cell border is fitted by a shifted cell instead of being rejected; events are never averaged across grids |
| **Normalised space-time fit with a warped-support test** | [[surface.fit_cells|surface-fit_cells]] | shape thresholds independent of the scene's speed; cells whose velocity does not sharpen the edge are rejected even when they look planar |
| **Normal flow as a velocity measurement, signed direction gate** | [[track.track_events|track-track_events]] | 76–82 % of tracks stay on one rigid edge (was 47–57 %): the events' own flow updates the track's velocity and keeps it off edges moving the other way |
| **Chunked tracks for the initialisation** | [[track.track_chunks|track-track_chunks]] | tracks slide along their edge after ~5 s; cutting them removes most of the resulting rate bias |
| **Blind multi-start initialisation with rejection rounds** | [[warm.init_tracks|warm-init_tracks]] | 48 s of tracks make rate, depth and translation separable; the solution itself removes the drifted tracks |
| **Mean motion plus spline corrections** | [[traj.create_trajectory|traj-create_trajectory]] | a spinning target in eight numbers, with 1 s splines for what the lab platforms actually do |
| **Edge-aligned residuals and triangulation** | [[adjust.image_residuals|adjust-image_residuals]], [[geom.triangulate|geom-triangulate]] | the adjuster trusts what the event camera measures (across the edge) and is only gently guided along it |
| **Priors tuned to a spinning rigid target, with the gauges** | [[adjust.prior_residuals|adjust-prior_residuals]] | the strong velocity prior is what stops the translation from drifting along the bas-relief valley |
| **Predict–claim–correct per slice, the map as the tracker** | [[prog.step|prog-step]], [[prog.associate|prog-associate]] | the growing 3-D map claims events directly through the motion model and corrects the motion every slice |
| **Re-association under a held motion** | [[prog.reassociate|prog-reassociate]] | returning landmarks are claimed under their old ids, carrying associations across revolutions without a matching step |
| **Offline rate-scale closure by summed votes** | [[prog.closure_vote|prog-closure_vote]] | a vote over the rate (not the phase), summed over the recording, removes the alias lottery of per-attempt acceptance |
| **Phantom-landmark filter** | [[prog.plane_filter|prog-plane_filter]] | lamp reflections pass every event test and are triangulated behind the glass; only geometry catches them |
| **One adjuster with a dense-block Schur solver and a convergence stop** | [[adjust.refine|adjust-refine]], [[adjust.schur_setup|adjust-schur_setup]], [[adjust.image_blocks|adjust-image_blocks]] | 6× faster iterations without sparse matrices, and budgets that are ceilings; the run went from ~1060 s to ~190 s |

What is deliberately **not** novel: Rodrigues' rotation, uniform cubic B-splines, the pinhole and equidistant lens models, the Kalman filter equations, Levenberg–Marquardt with Marquardt scaling, the Cauchy loss, the DLT, the Schur complement and Sherman–Morrison. Those pages carry the "Standard Technique" box.
