# Contributing & Git Workflow Guidelines

This repository follows a structured, professional Git workflow for our 6-member CDIO team (*Visión por Computador*, ETSII – UPM).

> **Mandatory Before Starting Work:** Read [`CONTEXT.md`](./CONTEXT.md) (shared project memory, frozen interface contracts, ownership map, and change log). If you use an AI coding assistant, ensure it reads [`AGENTS.md`](./AGENTS.md) and updates `CONTEXT.md` §6.

## 1. Branching Strategy
- **`main`**: Always stable, tested, and ready for laboratory demonstration or Delivery 3 archival. Never push untested breaking code directly to `main`.
- **Feature / Subsystem branches**: Create short-lived branches from `main` using descriptive prefixes:
  - `feat/<area>-<topic>` — new capability (e.g., `feat/vision-otsu-walls`, `feat/firmware-zephyr-adapter`)
  - `fix/<area>-<topic>` — bug fix (e.g., `fix/control-axis-sign`)
  - `exp/<date>-<topic>` — experimental bench tuning & logs (e.g., `exp/2026-11-29-pid-tuning`)
  - `docs/<topic>` — documentation, references, Actas, Delivery 3 figures (e.g., `docs/sota-benchmarks`)

## 2. Commit Message Convention (Conventional Commits)
Use clear, atomic commits formatted as `<type>(<scope>): <imperative summary>`:
- `feat(vision): add manual 4-click homography fallback`
- `fix(planner): prevent diagonal corner cutting across walls`
- `exp(bench): record servo neutral and mechanical limits in test_log`
- `docs(sota): add verified CyberRunner ICRA 2024 comparison`
- `chore(repo): update requirements and gitignore`

## 3. Pull Requests & Verification Before Merging
Before opening a Pull Request into `main`:
1. Run offline unit tests:
   ```powershell
   .\.venv\Scripts\python.exe tools\run_unit_tests.py
   .\.venv\Scripts\python.exe firmware\enrico_esp32_e0r0\Cursori_labirinto.py --autotest
   ```
2. Update `docs/test_log.md` whenever hardware parameters (servo limits, HSV thresholds, PID gains, measured FPS/latency) change.
3. Never commit raw video recordings, temporary debug images, or `.venv/` (handled by `.gitignore`). Keep only curated benchmark summaries/figures for Delivery 3.

## 4. Team Ownership Map
- **Software, Vision & Control (`src/`, `tools/`, `config/`)**: Lorenzo Montineri
- **Firmware & Actuation (`firmware/`)**: Manuel Sánchez Monge / Enrico Ganora
- **Hardware & Integration (`config/`, `docs/test_log.md`)**: Enrico Ganora
- **Testing & Validation (`tools/`, `docs/test_log.md`)**: Krystian Adrian Maron
- **Documentation & Project Management (`docs/`, `README.md`)**: Pietro Gaidano / Edgar Jimenez Tapia
