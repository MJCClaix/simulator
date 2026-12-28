# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Language Rules

- **Always communicate in French** — all responses, explanations, and comments must be in French.
- **Write code in English, comments in French** — identifiers, variable names, function names, and string literals should be in English, but all inline comments and docstrings must be written in French.

## Project Overview

Standalone 3D simulator (MuJoCo) of the robot of a robotics club. It reproduces the physics of the robot, its embedded software (TCP commands) and its camera (softcam virtual camera, Windows and Python 3.14 only). Uses UV as the package manager.

## Commands

```bash
# Run the simulator (PowerShell, from src/)
uv run python -m simulator.simulator

# Type-check
uv run mypy src/

# Install dependencies
uv sync
```

There are no tests at this time.

## Custom Skills

### Manual Invocation Skills
Invoke with `/skill-name` in the chat:

**Code Quality & Audits**
```
/cc-audit-structure [--fix]    # Audit structure, naming, order, comments, dead code
/cc-audit-bugs [--fix]         # Detect bugs and generate categorized report
/cc-audit-full [--fix]         # Complete audit (structure + bugs + report)
```

**Documentation**
```
/doc-writer [--update]         # Write/update project documentation and docstrings
/readme-writer [--create]      # Write/update README.md with complete structure
```

**Skill Authoring**
```
/skill-creator                 # Interactive guide to create skills and agents
```

### Auto-Invocation Skills
Automatically invoked by Claude when needed:
- `git-ops` — Git operations (merge, rebase, branch management)
- `shell-exec` — Shell commands and scripts execution
- `diagnose` — System monitoring and performance diagnostics
- `devtools` — Package managers, build systems, CI/CD
- `linux-terminal` — Coordinator for complex terminal workflows

## Available Agents (14 agents)

14 specialized agents for analysis and optimization tasks:

### 🔍 Exploration
- `explorer-global` — Project architecture overview
- `explorer-precise` — Targeted code search

### 🐍 Python & Performance
- `python-optimizer` — Code optimization (algorithms, memory, I/O)
- `python-refactorer` — Refactoring and maintainability
- `python-type-expert` — Advanced typing (type hints, generics)
- `performance-profiler` — Profiling, benchmarking

### 🏗️ Architecture & API
- `architecture-reviewer` — Architectural review (SOLID, patterns)
- `api-designer` — REST/gRPC API design with OpenAPI

### 🔒 Quality & Security
- `security-auditor` — Security audit (OWASP Top 10)
- `bug-finder` — Bug detection (logic, concurrency, resources)
- `test-engineer` — Unit tests, coverage
- `structure-auditor` — Code coherence audit

### 📚 Documentation & Infrastructure
- `documentation-writer` — Docstrings, guides, API documentation
- `code-fixer` — Apply fixes from audit results

Agents are parallelizable or perform subtasks completely different from the main task.

## Rules for Claude Code

1. **Never commit without explicit authorization** — Always ask for permission before running `git commit`, `git push`, or any destructive git operations.
2. **Do not modify code without being asked** — Only write code when explicitly requested by the user.
3. **Follow project code style** — All code must follow the existing style and conventions of this project.

## Architecture

Entry point: `src/simulator/simulator.py` (`main()`). Imports are rooted at `src/` (`from simulator.xxx import ...`), so `src/` must be on the Python path.

The simulator runs:

1. **Main process** — builds the MuJoCo model, steps the physics, applies the motor consigns to the actuators and updates the 3D viewer.
2. **Robot software thread** (`SoftwareBase`) — reproduces the Arduino firmware of the real robot: receives command frames over a TCP server, sends ACKs and computes the motor consigns.
3. **Camera process** (`camera_process_main`, `spawn` context) — rebuilds the model, renders the camera with MJRF (Filament, OpenGL), adds noise and blur, and publishes the images to the softcam virtual camera.

**Data flow**: TCP client → robot software → motor consigns → MuJoCo physics → shared memory (physics state, protected by a lock) → camera process → softcam

### Key Files

| File | Role |
|------|------|
| `src/simulator/simulator.py` | Entry point, physics loop, camera process |
| `src/simulator/camera_renderer.py` | Off-screen camera rendering (MJRF) |
| `src/simulator/paths.py` | Paths to the assets |
| `src/simulator/scenes/scene_model.py` | Scene: table, borders, light, camera |
| `src/simulator/robots/robot_model.py` | Base class of the robots |
| `src/simulator/robots/robot_2026/` | 2026 robot: model assembly and motor mixing |
| `src/simulator/robots/softwares_base/` | Base of the robot software, its configuration and WiFi driver |
| `src/simulator/specs/` | Pydantic models of the robot specs and scene parameters |

### Configuration (`assets/simulator/`)

- `robots/2026/robot.urdf` — robot model (meshes in `meshes/`)
- `robots/2026/specs.json` — motor and wheel specs
- `robots/2026/software_configs.json5` — robot software configuration (network, protocol, limits)
- `scenes/2027/params.json` — table dimensions
- `textures/` — table, wood and ArUco textures
