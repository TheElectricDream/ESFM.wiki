# Running On A Jetson

**Can the pipeline run on a Jetson Orin as a plain executable, with no MATLAB installed? Yes, but not with the standalone of the [[Deployable Package|Deployable-Package]].** That standalone is built by MATLAB Compiler and needs the MATLAB Runtime, which does not exist for Linux on ARM. The route to a self-contained ELF is MATLAB Coder: it turns MATLAB into C++ that depends only on the C++ standard library, which the Orin's own compiler builds. The licences for it (MATLAB Coder, Embedded Coder, GPU Coder) are installed.

## What Stands In The Way Today

Measured on 2026-10-11 with MATLAB Coder's readiness screener and a real code-generation attempt on `deployable.run_pipeline` (72 files):

**Functions Coder does not support (14 call sites, all at the edges of the pipeline):**

| function | where | replacement |
| --- | --- | --- |
| `h5read` ×4 | [[io.load_events|io-load_events]] | read the recording through the HDF5 C library with `coder.ceval`, or have the Studio write a flat binary of the four columns that a few lines of C read |
| `regexp` ×4 | [[io.read_calibration|io-read_calibration]] | ship the intrinsics as a small text file of numbers (`fscanf`) |
| `writetable` ×3, `mkdir` | [[io.export_result|io-export_result]] | `fprintf` the CSV tables and the PLY; `save` of the MAT file goes too |
| `findgroups` ×2 | [[surface.fit_cells|surface-fit_cells]], [[prog.seed_candidates|prog-seed_candidates]] | sort the keys and take `diff` |

**Patterns Coder rejects (found by the code-generation run, which stops at the first):**

| pattern | where | replacement |
| --- | --- | --- |
| struct fields added after the struct is used (`cfg.surface.sigma_s` computed from `cell_s`) | [[config|config]] | build each section as one struct literal |
| struct arrays that grow (`live(end+1) = s`), cell arrays of histories, `{done.hist}` | [[track.track_events|track-track_events]], [[prog.update_candidates|prog-update_candidates]], [[prog.seed_candidates|prog-seed_candidates]] | preallocated arrays with a fixed capacity and a count, `coder.varsize` |
| cell results of `rangesearch` flattened with `horzcat(nb{:})` and `cellfun('length', …)` | [[prog.associate|prog-associate]], [[prog.closure_vote|prog-closure_vote]], [[prog.find_ambiguous|prog-find_ambiguous]], [[prog.update_candidates|prog-update_candidates]], [[track.track_events|track-track_events]] | `rangesearch` itself is supported; its cell output becomes a pair list through a loop, or a grid-bucket neighbour search |
| `sparse` selectors and the sparse solver path | [[adjust.schur_setup|adjust-schur_setup]], [[adjust.jacobian|adjust-jacobian]] | the Schur path already needs no sparse solve; the small selector becomes `accumarray`; the sparse path is simply left out |
| `onCleanup`, `datetime`, `jsonencode` | I/O and reporting | drop or replace |

Everything else the pipeline uses (Rodrigues, B-splines, `accumarray`, `eig`, `svd`, `pageinv`, `pagemtimes`, `KDTreeSearcher`, `knnsearch`, `histcounts`, `interp1`, `prctile`) is supported.

## The Plan

1. **I/O boundary (a day).** A flat binary event format written by the Studio's conversion (or an HDF5 read through `coder.ceval`), a numeric calibration file, `fprintf` outputs.
2. **Static configuration (an hour).** `config.m` as struct literals; the Studio's overrides are already written into the generated `deployable.config`.
3. **The dynamic containers (most of the work, several days).** Tracks, candidates and neighbour lists as fixed-capacity arrays. The algorithms do not change; the bookkeeping does. Each rewrite is checked against the MATLAB result on ROT-NOM, as the Schur solver was.
4. **Generate and build (a day).** `codegen -config:exe` targeting ARM64 Linux, with Coder generating its own linear-algebra code (no LAPACK dependency), then `make` on the Orin; or the MATLAB Coder Support Package for NVIDIA Jetson, which builds on the Orin over SSH. GPU Coder can later move the per-event stages (the plane fits, the warps) to CUDA.

Estimate: one to two weeks of focused work for someone who knows the code. The result is a single executable that reads a recording and writes the cloud, on the Orin's CPU, with no MATLAB, no Runtime and no Python. A rough speed expectation: the Orin's cores are a third to a quarter of a desktop core, so a few minutes for a 125 s recording, before any GPU work.
