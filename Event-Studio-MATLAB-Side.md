# Event Studio: The MATLAB Side

The `+studio` package. Nothing here is part of the pipeline; it connects a MATLAB session to the Studio's server and runs what the server asks.

| function | role |
| --- | --- |
| `studio.start(root, openBrowser)` | Fixes the shell for `system()` if needed (`studio.ensureShell`), runs `studio.setup`, starts the Python server if none is running for the project (`webapp/app.py` with a ready file), connects this session as the worker, and opens the browser. Every stage prints a `[Event Studio]` line. |
| `studio.setup(force)` | Finds a Python 3.10+, builds (or checks) the Studio's own environment outside the project (`~/.cache/event-studio/venvs/<key>`) with `webapp/setup_env.py`, installing numpy, h5py, dv-processing and paramiko from PyPI; bootstraps pip where the system Python has no `ensurepip` (Ubuntu, Jetson). Later runs only check, in about a second. |
| `studio.stop` | Disconnects the worker and stops the server. |
| `studio.status` | The running server for a project, from `.studio_cache/studio.json`, if it answers. |
| `studio.serve(port, token, root, serverPid)` | The headless worker the server starts when you press Start MATLAB: connects and runs until the server exits. |
| `studio.ensureShell` | Some containers (distrobox) set `SHELL` to a bare name; MATLAB's `system()` then fails for every command. This points `MATLAB_SHELL` at a real shell for the session. |
| `studio.Worker` | The command loop. Connects with `tcpclient`, reads one JSON line per command and dispatches: `eval` and `step.run` run code in the base workspace with the output captured through MATLAB's diary (so the page can stream it), `ws.list` / `ws.inspect` describe the workspace, `config.load` rebuilds `cfg` from the generated `studio_config.m` (config.m plus overrides), `view` builds the pictures, `lint` runs the Code Analyzer on a temporary copy and reports which names exist nowhere, `build.standalone` runs the compiler, `edit` opens a file in the MATLAB editor. |
| `studio.describe` | What the inspector shows for a value: class, size, a short preview, and on request its fields, elements or numbers; with `'flatten'`, a struct as a list of leaf fields (how the parameter page reads `cfg`). |
| `studio.view` | The views of a workspace value: event frames (polarity, count, accepted, flow), 3-D event clouds, event rate, a trajectory's rate / angle / translation, landmark clouds with the camera path, tracks drawn over the events, the loop log, the closure votes, plain series and images; `'suggest'` lists which fit a value. Frames are returned as RGBA bytes, clouds as float32 bytes, both base64. |

A step is run exactly as `main.m` would run it: the step's text is `evalin('base', …)`, so its variables appear in the workspace as they would after running `main.m` to that point. The Configuration step additionally rebuilds `cfg` through `studio_config.m` when overrides exist, so derived values follow the overrides.
