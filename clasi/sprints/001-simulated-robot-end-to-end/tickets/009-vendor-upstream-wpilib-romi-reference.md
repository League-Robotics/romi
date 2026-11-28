---
id: "009"
title: "Vendor upstream WPILib Romi reference"
status: in-progress
use-cases: [SUC-006]
depends-on: ["001"]
github-issue: ""
issue: vendor-upstream-wpilib-romi-reference.md
completes_issue: true
---
<!-- CLASI: Before changing code or making plans, review the SE process in CLAUDE.md -->

# Vendor upstream WPILib Romi reference

## Description

Spec 3.9. Copy `https://github.com/wpilibsuite/wpilib-ws-robot-romi` at commit
`8948c99` (v1.4.0) into `reference/wpilib-ws-robot-romi/` without git history.
It does not need to build. Record provenance and licence situation.

## Owned paths

`reference/wpilib-ws-robot-romi/**` only (including `reference/wpilib-ws-robot-romi/UPSTREAM.md`).
No other ticket may write there.

## Acceptance Criteria

- [ ] Tree contents match upstream commit `8948c99` (verify by `git clone` + `git checkout 8948c99` and a recursive diff excluding `.git`); no `.git` dir inside.
- [ ] `UPSTREAM.md` records URL, full commit hash, version, retrieval date, ISC licence per `package.json`, the absence of a LICENSE file, and the result of checking the bundled `ServoT3` library's terms (state clearly if unresolved).
- [ ] `UPSTREAM.md` also lists, as a quick index for ticket 013, where in the tree the HALSim channel mapping, LSM6 IMU driver, pin-config firmware pattern and low-voltage cutoff live.
- [ ] Large generated/binary files excluded if any (note in UPSTREAM.md); repo size increase reported.

## Testing

- **Verification command**: `diff -r reference/wpilib-ws-robot-romi <fresh-clone-at-8948c99> -x .git -x UPSTREAM.md` shows no differences.
