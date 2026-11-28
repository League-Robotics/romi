---
status: in-progress
sprint: '001'
tickets:
- 001-009
---

# Vendor the upstream WPILib Romi repository as a reference copy

Specification section 3.9.

- Copy <https://github.com/wpilibsuite/wpilib-ws-robot-romi> at commit
  `8948c99` (v1.4.0) into the repository under a clearly named reference
  directory, without its git history. It does not need to build.
- Record the upstream URL, commit and licence situation (ISC per
  `package.json`, no LICENSE file; check the bundled `ServoT3` terms) in a
  note beside it.

No hardware needed.
