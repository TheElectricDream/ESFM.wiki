# Deployable Package

`+deployable` is the pipeline as one self-contained package, generated from the production tree by `diagnostics/make_deployable.py` (or the Studio's Build page): the packages `+io +geom +surface +track +warm +traj +adjust +prog` copied as nested packages with every reference rewritten to `deployable.<pkg>`, `deployable.config` (the production constants with the recording, the time window and the output folder as arguments, plus any parameter overrides baked in), `deployable.run_pipeline` (`main.m` as a function, without the figure) and the calibration file. It calls nothing in the prototyping tree and should not be edited by hand; `generated.json` records when and with which overrides it was made.

## Run It In MATLAB

```matlab
deployable.run_pipeline('/path/ROT-NOM.hdf5', 'out', 60, 185)
```

## Build The Standalone

```matlab
deployable.build_standalone     % MATLAB Compiler; about 15 s
```

writes `build_deployable/standalone/posefromevents` and `run_posefromevents.sh`. The executable needs the MATLAB Runtime of the same release (or a full MATLAB installation) and runs on x86-64 Linux:

```bash
build_deployable/standalone/run_posefromevents.sh ~/Applications/MATLAB/R2026a \
    /path/ROT-NOM.hdf5 out 60 185
```

On ROT-NOM it reproduces the production result to the last digit (675 landmarks, same residual) in about 190 s.

## Why It Exists

Two reasons: a build that a colleague can run without opening MATLAB, and the starting point for a MATLAB-free executable on the Jetson, since a single package with no dynamic path dependencies is what MATLAB Coder needs; see [[Running On A Jetson|Running-On-A-Jetson]].
