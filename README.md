# Robust Agentic 3D Scene Assembly

A proof-of-concept pipeline that makes AI-agent-driven 3D scene construction
in Unity more reliable, by validating and repairing spatial errors (collision,
connector misalignment, grouping mistakes) that naive agent tool calls
introduce.

Built for the 24-Hour Research Challenge: Robust Agentic 3D Scene Assembly.

---

## The problem

An AI agent building a 3D scene (conveyors, floor, moving parts) via tool
calls like `create` / `move` / `resize` / `connect` is good at issuing the
calls, but bad at getting the numbers right: small gaps, overlaps,
misalignment, and inconsistent handling of grouped objects (e.g. resizing a
conveyor's bed without its legs). Errors also compound silently across many
sequential calls with no validation in between.

This project builds a lightweight architecture to catch and, where possible,
automatically fix these errors — and to demonstrate the difference between a
naive agent's output and a validated, repaired one, with real measured
evidence.

## Architecture

Four layers, matching the brief's suggested research direction:

| Layer | File(s) | Job |
|---|---|---|
| **State representation** | `scan_scene.py`, `track_play.py` | Captures the scene's real geometry (static) and a moving object's actual trajectory (dynamic, during Play mode) |
| **Tool calls** | `unity_client.py` | Thin, generic interface to Unity's `manage_gameobject`/`manage_editor` tools (via [MCP for Unity](https://github.com/CoplayDev/unity-mcp)) — shared by both construction and repair |
| **Validation** | `rules.py`, `path_rules.py`, `check_scene.py` | Structural checks (collision, connector gaps, height, sibling-count, grouping) and trajectory checks (stuck detection, motion-mode shifts, expected-vs-actual path), unified into one prioritized, structured issue report |
| **Repair** | `fix_scene.py` | Executes deterministic fixes for unambiguous issues, and interactively asks for human input on genuinely ambiguous ones (never guesses) |

`run_pipeline.py` runs all four layers end to end: scan → static checks →
Play mode → trajectory recording → unified report → repair loop, with a
fresh state capture after every single fix.

### Key design decisions

- **No free-form placement.** Objects are validated against their actual
  geometry (position, rotation, size), not assumed correct because a tool
  call succeeded.
- **Never guess on ambiguity.** If a rule finds more than one valid
  candidate (e.g. an object touching two possible parents), it's flagged for
  a human decision, not silently resolved.
- **The floor is a hard-coded special case.** It's excluded from grouping
  entirely and is never a valid target for any repair action — enforced at
  two independent points in the code as defense-in-depth.
- **Repairs are validated, not assumed correct.** After any resize/reparent,
  the pipeline checks whether children stayed rigid with their parent
  (`group_rigidity_check`) and re-records a fresh play-trace, since a fix
  that looks correct statically can still change real dynamic behavior.

## What's tested and confirmed working

- **Collision detection** — rotation-aware (OBB/SAT-based), correctly
  distinguishes real interpenetration from mere surface contact
- **Connector-gap detection and repair** — decomposes a gap into
  along-length vs. lateral components; closes pure length-axis gaps
  automatically, asks for input on lateral ones
- **Grouping/reparenting detection and repair** — finds orphaned child
  objects (e.g. legs that were positioned correctly but never actually
  parented) and proposes/executes the correct fix
- **Mover-aware grouping** — a moving object at rest against a conveyor is
  correctly excluded from being misclassified as a structural child
- **Height/sibling-count consistency checks**
- **Play-mode trajectory validation** — confirms a moving object's actual
  contact sequence matches the expected connector chain

See `docs/findings.md` for the full list of confirmed findings, each with
real measured evidence, plus a log of real bugs found and fixed in the
validator itself during development.

## Setup

**Requirements:** Unity 2022 LTS or later, Python 3.10+, the
[MCP for Unity](https://github.com/CoplayDev/unity-mcp) package.

1. **Install MCP for Unity** in your Unity project: `Window → Package
   Manager → + → Add package from git URL` →
   `https://github.com/CoplayDev/unity-mcp.git?path=/MCPForUnity#main`
2. **Run the setup wizard**: `Window → MCP for Unity` → Auto-Setup → Start
   Bridge → set transport to **HTTP** (not stdio).
3. **Python environment:**
   ```
   cd unity_agent_pipeline/pipeline
   python -m venv venv
   source venv/bin/activate     # or venv\Scripts\activate on Windows
   pip install mcp
   ```
4. **Confirm connectivity** — with Unity open and the bridge running, run
   any script (e.g. `python scan_scene.py`) and confirm it connects and
   lists your scene's objects.

## Usage

Run individual layers:
```
python scan_scene.py      # static snapshot of the current scene
python track_play.py      # records a moving object's trajectory (Unity must be in Play mode)
python rules.py            # static structural checks
python path_rules.py       # trajectory checks
python check_scene.py      # unified, prioritized issue report
python fix_scene.py        # repair loop (reads Unity live, fixes issues one at a time)
```

Or run the whole thing end to end:
```
python run_pipeline.py
```

## Repo structure

```
unity_agent_pipeline/
├── pipeline/
│   ├── scan_scene.py       # static state capture
│   ├── track_play.py       # dynamic (play-mode) trajectory capture
│   ├── rules.py             # static structural validation rules
│   ├── path_rules.py        # trajectory validation rules
│   ├── check_scene.py       # unified structured issue report + repair classification
│   ├── fix_scene.py         # repair execution loop
│   ├── run_pipeline.py      # runs all layers end to end
│   └── unity_client.py      # thin Unity MCP tool-call interface
├── data/scans/               # saved snapshots and play-traces (JSON)
├── docs/
│   └── findings.md           # full findings log with real evidence
└── README.md
```