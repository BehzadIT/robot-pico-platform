# Pico Agent Guide

## Ownership

Pico owns deterministic control, command admission/freshness, stop/recover,
encoders, motor outputs and final safety authority. Transport packages intent;
control decides actuator behavior. Preserve this independent repository's
ownership and release boundary.

## Start And Navigate

- Read `docs/README.md` and nearest path-specific instructions.
- In the integrated workspace, use parent `../AGENTS.md` for shared navigation
  and `../docs/operations/human-agent-working-contract.md` for authorization,
  physical setup, owner questions and proportional communication.
- Use `docs/runtime-boundaries.md` for control/service ownership and
  `docs/firmware-architecture.md` for runtime composition. Read protocol,
  motor/encoder, logging, wiring and known-issue references only when relevant.
- Read `docs/code-documentation.md` before source edits and
  `docs/development-workflow.md` for deployment, USB diagnostics and file layout.
- In a standalone clone, use local docs and identify missing shared context
  only when it prevents a concrete decision.

## Execution

- Before non-trivial edits, briefly state ownership and the decision-relevant
  implementation reason. Scale communication to risk and avoid repeating it
  for routine continuation of the same task.
- Identify the deployed application before depending on its capabilities.
  MicroPython, migrated C++ and clean C++ targets are separate applications.
- Use `tools/robot_adapter.py` for structured verification. Use
  `tools/pico_cpp_deploy.py` for C++ and `tools/pico_deploy.py` only for an
  intentional MicroPython deployment; never choose a target from a transient
  serial node or silence alone.
- Keep control timing independent of network/logging progress. Document
  non-obvious failure, freshness, concurrency and hardware assumptions.
- Preserve staged watchdog settings unless the task explicitly changes them.
- Preserve unrelated work and keep firmware edits in this repository. Update
  affected shared contracts with protocol/wiring/ownership changes and record
  parent pointers only for integrated snapshots.
