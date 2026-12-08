# Handoff: state of the repository (2026-12-08)

Read this first if you are picking up CoreDrone. It says what works, what doesn't, and what to do
next. For how things work, follow the links into [architecture](architecture.md),
[interfaces](interfaces.md), [simulation](simulation.md) and the [ADRs](adr/README.md).

## In one paragraph

The whole autonomy stack exists and works in simulation: Gazebo Harmonic + ArduPilot SITL fly a
generated warehouse, read QR codes and AprilTags, attribute each read to a rack slot, land, and export
a CSV that `sim/evaluation` scores against ground truth. **Nothing has run on real hardware.** The
parts are chosen ([real/BOM.md](../real/BOM.md)) but three items needed to fly are not on the list.
The backend upload (HTTP to the Companion App's Supabase) is a stub. The critical and high findings
from the [2026-11-05 audit](audits/2026-11-05.md) that concern flight safety are fixed. The ones
left open are deployment, security-hardening and phase-2 work (see below).

## What works today

| Area | Status | Evidence |
|---|---|---|
| Dev environment (Docker + `just`) on macOS, Windows/WSL2, Linux | works | [onboarding/](onboarding/), published image `ghcr.io/inventorymanagementvip/coredrone-dev` |
| SITL takeoff / hover / land | works | `sim-smoke` workflow, green on every push |
| Full scan mission on `sim_small` + evaluation | works | `nightly` workflow, green every night through 2026-12-07 |
| ROS packages (13), unit + launch tests | build and pass on amd64 and arm64 | `ci` workflow |
| Drone → backend record format | defined, validated | [contracts/](../contracts/README.md) |
| Flight-safety fixes from the audit (F01–F04, F08, F10–F12, F14, F15) | fixed, with regression tests | commits `faf9994`, `66cac5b` |
| Layout geometry checks (part of F05) | deck heights must ascend and stay inside the rack; aisle and rack IDs must be unique | `inv_layout/test/test_layout.py` |

## Known problems

### CI

- The last `ci` run on `main` (`ea12f77`, 2026-12-03) failed in **build-test (amd64)** while building
  the dev image: `./gradlew assemble` for Micro-XRCE-DDS-Gen exited 1. The same commit built the same
  image fine in `sim-smoke` and every nightly since, and arm64 passed. It ran while `docker-publish`
  was rewriting the registry build cache, so it looks like a cache miss followed by a transient
  Gradle download failure, not a code problem. Any push re-runs it. If it recurs, add a retry
  around that `RUN` in [docker/dev.Dockerfile](../docker/dev.Dockerfile) (this rebuilds the image
  cache once, about 1 h of CI).
- `docker-publish` is not gated on `ci` or `sim-smoke` passing (audit F13).
- The nightly mission only checks that at least one item was read; recall and attribution scores
  are reported but not gated (audit F17).

### Open audit findings

See [audits/2026-11-05.md](audits/2026-11-05.md) for evidence and suggested fixes.

| ID | Severity | What's left | Blocked on |
|---|---|---|---|
| F05 | High | Route-segment clearance, rack/aisle overlap and vehicle-footprint checks before arming | nothing; next software task |
| F06 | High | No procedure that registers the VSLAM frame to surveyed warehouse coordinates | hardware + VSLAM bench test |
| F07 | High | Corridor checker always reports UNKNOWN (nvblox is phase 2); a blocked corridor only WARNs | phase 2 |
| F09 | High | No DDS security, no MAVLink signing, mavlink-router TCP 5760 and broadcast GCS open. Foxglove is now loopback-only on the vehicle | site network decisions |
| F13 | Medium | Mutable base-image tags, unpinned `pymavlink` in Jetson/Isaac images, no checksum on `just`, Actions pinned by tag, no SCA/SBOM | nothing |
| F16 | Medium | Per-scan SQLite commits, full-table exports, unbounded in-memory state | only matters at warehouse scale |
| F17 | High | More failure-path tests (SITL fault injection, shutdown exit codes) | nothing |
| F18 | High | `HttpBackend.upsert()` always raises; vehicle defaults to the `mock` backend | contract sign-off with the app team |

The audit's [reproduction script](audits/reproduce_2026_11_05.py) is a record of the defects as
found. It now fails by design, because the defects are fixed. Do not add it to CI.

### Hardware (from [real/BOM.md](../real/BOM.md))

Flight is blocked by parts that are not on the list: **RC transmitter + receiver** (safety pilot),
**NVMe SSD** (Isaac ROS), **Jetson power from the battery**. A downward rangefinder is recommended.
Everything under `real/` is a skeleton; values waiting on hardware are marked `TODO(hardware)`.
The OAK-D Lite is not in Isaac ROS's documented cameras, so the first bench test is VSLAM on it
([real/sensors/README.md](../real/sensors/README.md)).

### Team / process

- The GitHub teams named in [.github/CODEOWNERS](../.github/CODEOWNERS) don't exist yet, so
  CODEOWNERS enforces nothing. Branch protection and required checks have not been audited.
- [app/README.md](../app/README.md) still needs the Companion App repository link.
- [docs/datasets.md](datasets.md) has no shared storage location yet.

## Phase-2 stubs

Marked `TODO(phase-2)` in the code (`git grep "TODO(phase-2)"`): nvblox corridor check, Isaac GPU
AprilTags, rtabmap localization backend, Isaac VSLAM status relay, HTTP uplink backend, confidence
fusion and record corrections, mission retries / rescans / corridor-blocked hold, 1D barcodes in sim.
Each raises or logs clearly when selected.

## Suggested next steps, in order

1. **Get CI green**: confirm the next `ci` run on `main` passes (see CI above).
2. **Buy the missing flight parts** and run the OAK-D Lite VSLAM bench test. It decides whether the
   localization plan holds.
3. **Sign off the backend contract** with the app team ([contracts/README.md](../contracts/README.md))
   and implement `HttpBackend` (F18). Rows the mock backend marked synced will not re-send on their
   own when you switch.
4. **Finish F05**: validate every route segment's clearance before arming.
5. **Gate the nightly mission** on recall/attribution thresholds, and gate image publishing on tests.
6. Before any flight on a shared network: F09 (MAVLink signing, firewall, DDS security) and F06
   (frame registration). Use [real/flight_test/checklist.md](../real/flight_test/checklist.md).

## Where things are

| Need | Go to |
|---|---|
| Commands | `just --list`; the table in the [README](../README.md) |
| Why a choice was made | [ADRs](adr/README.md) (monorepo, Jazzy, ArduPilot DDS, swappable localization, Gazebo Harmonic, label attribution, py_trees, store-and-forward, hardware baseline) |
| Original scope of the scaffold | [drone-repo-setup-brief.md](../drone-repo-setup-brief.md) |
| Pinned upstream sources and patches | [deps/README.md](../deps/README.md) |
| Flight-controller parameters | `real/flight_controller/params/`, `sim/params/sim.parm`; check names with `just params-check` |
