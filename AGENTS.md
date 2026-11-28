# Instructions for AI Coding Assistants (`AGENTS.md`)

This repository is shared by a 6-member university robotics team (ETSII – UPM) working in parallel across vision software, embedded firmware, hardware calibration, and documentation.

**Every AI agent working on this repo MUST follow these rules:**

1. **Read Context First:** Before proposing or editing any code, read [`CONTEXT.md`](./CONTEXT.md) and [`CONTRIBUTING.md`](./CONTRIBUTING.md) in full.
2. **Respect Subsystem Ownership:** Check the Ownership Map in `CONTEXT.md` §3. Ask which team member you are assisting and only edit files belonging to their subsystem unless explicitly instructed to perform cross-subsystem integration.
3. **Never Silently Break Frozen Interface Contracts:** Check `CONTEXT.md` §4 (Serial Protocol, Coordinate Frames/IK geometry, `config/system_config.json` schema). If a requested change alters any contract:
   - Warn the user explicitly before editing,
   - Bump the contract version in `CONTEXT.md` §4,
   - Note the exact impact in `CONTEXT.md` §6 so the other subsystem owner can update their side.
4. **Scientific Integrity (Delivery 3 Requirement):**
   - **Never fabricate** latency numbers, accuracy metrics, benchmark tables, or bibliographic citations.
   - All mathematical methods and literature references must be real, verifiable, and recorded in `docs/references_and_sota.md` (aligned with Szeliski 2022 and course material).
   - All hardware/performance metrics must come from actual experimental measurements recorded in `docs/test_log.md` or `logs/*.csv`.
5. **Professional Git Hygiene:**
   - Never commit directly to `main` for feature/firmware/experimental work; use dedicated branches (`feat/`, `fix/`, `exp/`, `docs/`) and Conventional Commits.
   - Run verification tests before committing (`python tools/run_unit_tests.py` and `python firmware/enrico_esp32_e0r0/Cursori_labirinto.py --autotest`).
   - Always append a concise dated entry to `CONTEXT.md` §6 (Decision & Change Log) stating **who** made the change, on **which branch**, **what** changed, and whether any **interface contract** was affected.
