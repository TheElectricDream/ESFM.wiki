# Event Studio: The Server

`+studio/webapp/app.py` starts the server; the code is in `studio_server/`, one module per area. Standard library only for the HTTP side; numpy and h5py for the data; dv-processing for AEDAT4 and the camera; paramiko for the remote camera.

| module | role |
| --- | --- |
| `server.py` | The HTTP routes (`/api/...`), the server-sent event stream (`/api/stream`) the page listens to, static files, start-up (ports, the ready file, an optional headless MATLAB). |
| `matlab_link.py` | The worker connection: listens on a local port, authenticates the worker by token, sends one command at a time and waits for its answer; streams a running command's diary file to the page; starts and stops a headless MATLAB. |
| `pipeline.py` | `main.m` split at its `%% [step]` markers into steps, each with the functions it calls (and reaches), the `cfg` sections it reads and the variables it assigns; runs steps in order; marks steps stale when their code, a parameter they read or a function they reach changes; a new input recording resets everything. |
| `config_model.py` | `config.m` parsed into documented parameters (the FIXED / DERIVED / EXPERIMENT tags), the overrides, the generated `studio_config.m` (a copy of `config.m` with the overridden right-hand sides replaced, so derived values follow) and saving overrides back into `config.m`. |
| `code_index.py` | The pipeline's `.m` files: listing, reading, saving with a backup and on-disk conflict detection, help text, callers, completion symbols. |
| `lint.py` | The live code checks: a MATLAB tokenizer, unknown `pkg.function` calls with "did you mean", `cfg` fields `config.m` does not define, names used but never assigned (confirmed by MATLAB), plus the Code Analyzer's messages. |
| `recordings.py` | AEDAT4 / HDF5 recordings in memory: frames, time surfaces, counts, 3-D clouds, hot pixels, the event-rate timeline, conversion to HDF5. |
| `live.py` | The live stream: a local camera (dv-processing), a replayed recording, or the remote camera; frames and clouds of the last seconds; camera controls; recording to AEDAT4 or HDF5. |
| `remote.py` | The remote camera over SSH: copies `remote/agent.py` and the setup script to the remote computer, sets up its Python environment there, starts the agent and reads its framed event stream from the agent's stdout. |
| `calibration.py` | The OpenCV calibration XML files: read, edit, save, choose. |
| `build.py` | The deployable package: generate (`diagnostics/make_deployable.py`), compile (MATLAB Compiler, through the worker), test-run the executable, read its cloud. |
| `journal.py` | The journal: notes, summaries and automatic activity in `journal.jsonl`; export to Markdown. |
| `render.py` | Event frames and colours, shared by recordings and live. |
| `settings.py` | Settings kept between sessions (the remote camera's connection). |
| `hub.py` | The event hub: log lines and state changes fan out to every open page. |
| `common.py` | Paths, errors, backups, a memory guard (steps and headless MATLAB refuse to start below 4 GB free). |

The page itself (`static/`) is plain JavaScript modules, one per page, with CodeMirror 5 for the editors and three.js for the 3-D views, both vendored.
