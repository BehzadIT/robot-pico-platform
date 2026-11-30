# Pico Development And USB Diagnostics

## Runtime And Deployment

Use `tools/robot_adapter.py doctor --json` for passive toolchain discovery.
Select an application deliberately: `tools/pico_cpp_deploy.py` builds/flashes C++;
`tools/pico_deploy.py` uploads the managed MicroPython application. The latter
can terminate port holders, delete stale managed device files and reboot; it is
not a diagnostic attachment command and must not be used merely to obtain logs.

The legacy helper's `/dev/ttyACM0` default is a convenience, not device identity.
Resolve stable identity and supply the current port when needed. Preserve local
secrets privately and back up needed deployed files before intentional replacement.

## Diagnostic Sequence

Use stable USB identity/aliases, then resolve the current device node and inspect
port holders. Do not infer firmware or physical board variant from tty numbering.
A restricted process may not see host devices; absence in that process is not
proof of a disconnected board. Request host-level read-only discovery through
the available execution environment when needed; scripts do not elevate themselves.

Check deployed application identity and startup before investigating transport
or full integration. Treat a banner as application identity, not proof of an
exact binary. Keep raw capture in the task's disposable workspace and report
bounded summaries without credentials. Preserve useful physical observations
through the shared append-only evidence procedure.

An occupied port is a blocker for attachment/flashing. Report its holder and
ask the owner to disconnect the monitor; do not kill an editor. Silence does
not authorize reset, REPL injection, baud changes, target replacement or upload.
Follow the shared authorization/physical contract before disruptive operations.

## Serial Profile

Use 115200 baud, DTR asserted and RTS deasserted for bounded USB CDC diagnostics.
The Pico SDK ordinarily uses DTR to indicate a connected terminal; firmware can
change this with `PICO_STDIO_USB_CONNECTION_WITHOUT_DTR`. A silent console with
DTR deasserted therefore does not prove a stopped application.

Keep BOOTSEL unpressed for normal application USB attachment. Do not probe 1200
baud: SDK firmware can interpret that baud rate as a request to reset into
BOOTSEL. Monitor commands must not inject REPL interrupts or upload/reboot as a
fallback for missing output. Explicit line settings still cannot promise that
every USB implementation has no attachment side effects.

Primary references: [Raspberry Pi SDK USB stdio configuration](https://github.com/raspberrypi/pico-sdk/blob/master/src/rp2_common/pico_stdio_usb/include/pico/stdio_usb.h),
[pySerial open/DTR/RTS behavior](https://pyserial.readthedocs.io/en/stable/pyserial_api.html).

## Structure Pattern
- Use firmware-oriented structure, not web-app layering names.
- Prefer these parent directories and meanings:
  - repo-root `main.py` for the firmware bootstrap entrypoint.
  - `src/` for project-owned runtime code.
  - `src/app/` for bootstrapping, startup lifecycle, and top-level composition.
  - `src/control/` for drivetrain control logic, safety state machines, and closed-loop behavior.
  - `src/protocol/` for command schema, protocol validation, DTOs, acknowledgements, and error codes.
  - `src/transport/` for websocket, HTTP, request routing, and connection/session handling.
  - `src/platform/` for Pico/Wi-Fi/runtime integration details.
  - `src/hardware/` for hardware-facing drivers and pin-bound subsystems such as encoders or motor interfaces.
  - `src/support/` for logging and tightly scoped shared utilities.
  - `lib/` for deployed runtime dependency code and vendored libraries used by MicroPython on-device.
  - `settings/` for Pico-side configuration that is uploaded with the firmware.
  - `settings/config.py` for tracked non-secret runtime settings.
  - `settings/config.py` also owns the staged drivetrain watchdog settings. Keep the watchdog disabled during stabilization unless the current task is explicitly about watchdog rollout.
  - `settings/secrets.py` for local-only secrets such as Wi-Fi credentials; keep it out of git but include it in Pico uploads.
  - `tests/` for retained tests.
  - `experiments/` for bench scripts and temporary tuning work that should not sit at repo root.
- Do not use `services/` as a long-term catch-all. Split by responsibility:
  - control behavior goes to `control/`
  - hardware-facing code goes to `hardware/`
  - protocol objects go to `protocol/`
- Do not use `server/` as a broad bucket when the code is specifically transport or protocol handling.
- Keep the current architectural boundary intact while restructuring:
  - Pico remains authoritative for real-time control and safety.
  - transport/protocol code may request actions, but control and hardware ownership stay below `control/` and `hardware/`.
- For the current repo, the preferred target shape is:
  - repo-root `main.py` as a thin bootstrap entrypoint, delegating into `src/app/`.
  - `settings/` as the only root-level firmware config directory.
  - `settings/config.py` for tracked non-secret runtime configuration.
  - `settings/secrets.py` for local-only secrets that are uploaded to the Pico.
  - `src/transport/` for the websocket route handlers and session handling.
  - `src/protocol/` for request models, command parsing, protocol constants, and ack/error payload helpers.
  - `src/control/` for drive command management, drive targets, PID orchestration, drivetrain policy, and safety timing logic.
  - `src/hardware/` for encoder and hardware-bound modules.
  - `src/platform/` for Wi-Fi and MicroPython runtime-specific integration.
  - `src/support/` for logging and narrow shared helpers.
  - `lib/` for vendored libraries such as Microdot, websocket helpers, and third-party runtime packages.
  - `docs/` for reference material, including future hardware notes/assets.
  - `experiments/` for RPM tests, balancing scripts, and temporary bench programs.
- When adding a file, place it by hardware/control/transport responsibility first, and only use broad shared folders when reuse is already real.
