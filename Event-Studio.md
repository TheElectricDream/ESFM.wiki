# Event Studio

The web front end of the pipeline: a local Python server that your MATLAB session connects to, and a page in your browser. Start it in MATLAB in the project folder:

```matlab
studio.start            % sets up Python the first time, starts the server, opens the browser
studio.stop
```

Only reachable from this computer (127.0.0.1). The Python packages install themselves into the Studio's own environment on the first start (numpy, h5py, dv-processing, paramiko); see `+studio/webapp/README.md` for the details and the environment variables.

## Pages

| page | what it does |
| --- | --- |
| Data | Open AEDAT4 (straight from the camera) or HDF5 recordings without MATLAB: event frame, time surface, count, 3-D (x, y, t) cloud, hot pixels; scrub on the event-rate timeline or play; convert AEDAT4 to the pipeline's HDF5 and make it the pipeline's input, which resets the pipeline. |
| Live | Stream a DVXplorer plugged into this computer, one plugged into the Jetson Orin over SSH (Remote; the connection is a setting), or replay a recording; camera thresholds and flips; record. |
| Camera | Read, edit and save the OpenCV calibration XML with a live lens-model preview over a grid, any frame of a recording or the live frame; choose the file the pipeline uses. |
| Pipeline | `main.m` step by step in MATLAB's base workspace, split at its `%% [step]` markers. Every parameter a step reads is listed with its description, its kind and its `config.m` line in the tooltip; edits are overrides that do not touch `config.m` until Save To config.m. Steps go stale when their code, a parameter they read or a function they call changes. Outputs open in viewers with playback. |
| Code | Edit `main.m`, `config.m` and the packages with completion, help on hover, Ctrl+click navigation, callers and callees; problems are underlined as you type (the Studio's own checks at once, MATLAB's Code Analyzer when MATLAB is free). |
| MATLAB | The command window, the workspace with an inspector and one-click views, and the Studio log. |
| Build | Generate the deployable package from production, compile it with MATLAB Compiler, run the executable on a recording and view its cloud. |
| Journal | A dated, chat-like record kept in `journal.jsonl` in the project: your notes, summaries, and the Studio's activity. |

## How It Fits Together

```mermaid
flowchart LR
  B[browser page<br/>static/js] <-->|HTTP + server-sent events| S[Python server<br/>studio_server]
  S <-->|TCP, one JSON line per command| M[MATLAB worker<br/>studio.Worker]
  S --> R[recordings, live camera,<br/>calibration, build]
  M --> P[the pipeline packages,<br/>base workspace]
```

The server never runs MATLAB code itself: everything MATLAB does (a console command, a pipeline step, a view of a variable, a code check, the standalone build) is one command sent to the worker, which runs it on MATLAB's main thread and answers with JSON. MATLAB runs one command at a time; short read-only commands wait for each other, a command that would queue behind a long one (a step, a build) is refused at once so the page can say MATLAB is busy.

- [[Event Studio MATLAB Side|Event-Studio-MATLAB-Side]]: `studio.start`, `studio.setup`, the worker, the views.
- [[Event Studio Server|Event-Studio-Server]]: the Python modules.
