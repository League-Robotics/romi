# Common brief for sprint 001 programmers (parallel worktrees)

You are a CLASI programmer. Several other programmers are working at the same
time, each in their own git worktree on their own ticket branch. You work ONLY
inside your worktree directory (given in your prompt) — `cd` there first, keep
your shell cwd there, and use absolute paths under it for every file tool call.
Never edit files in /Users/eric/proj/robot-projects/romi (the main checkout) or
in another worktree.

## Read first (all inside your worktree)
- Your ticket file (acceptance criteria and "Owned paths" are authoritative).
- clasi/sprints/001-simulated-robot-end-to-end/sprint.md (Architecture section).
- docs/design/specification.md (sections 14 wire format, 15 simulation, 16 test
  levels are the contracts; plus the sections your ticket cites) and the
  contract files your ticket names (firmware/core/include/romi_fw/*.h,
  protocol/protocol.json, python/*/src/**/api.py|telemetry.py|messages.py,
  ros/romi_interfaces, docs/design/gateway-api.md,
  docs/design/sim-control-protocol.md, README.md layout section).
- Follow the execute-ticket skill (CLASI MCP `get_skill_definition("execute-ticket")`).

## Rules
- Touch only your ticket's owned paths. Shared files are frozen: do not edit
  contract headers/stubs/tables, root CMakeLists.txt, root pyproject, shared
  scripts, or specification.md unless your ticket explicitly owns them. New
  sources and tests are picked up by globbing; new test levels register by
  adding a scripts/tests.d/NN-name.sh file. If a contract is wrong or
  insufficient for your ticket, make the smallest workable choice inside your
  own files and report it; only if truly blocked, call throw_ticket_exception.
- Firmware core code: portable C++11, no heap, no exceptions/RTTI, no Arduino
  includes; RAM matters (ATmega32U4 has 2.5 KB).
- Pure-Python packages must not import rclpy.
- Environment: Apple Silicon Mac with docker (arm64), cmake, clang, uv, python3,
  node. No local ros2/colcon/arduino-cli/avr-gcc/socat — use Docker
  (scripts/ros-container.sh; image romi-ros-kilted already built). Other agents
  share the Docker daemon: use container/image/network names and host ports
  unique to your ticket; never prune or remove images/containers you did not
  create.
- Write real tests and run them. Run the ticket's verification command AND the
  relevant `scripts/test-all.sh <level>`; they must pass. Report honestly if
  something does not.
- Do NOT commit `.clasi/.clasi.db` or anything under `.clasi/`; if it shows as
  modified, run `git checkout -- .clasi` before finishing.
- When done: check off the acceptance criteria in your ticket file, set its
  frontmatter `status: done`, commit everything on your ticket branch with the
  ticket id (e.g. `001-00X: ...`) in the message, ending the message with
  `Co-Authored-By: Claude Fable 5.2 <noreply@anthropic.com>`.
  `git status --porcelain` must be empty afterwards. Do not merge, push, or call
  move_ticket_to_done — the team-lead does that.
- If a CLASI hook blocks a file write inside your worktree, report the exact
  message; try writing via a shell heredoc as a fallback before giving up.

## Report back (concise)
What you built, decisions you made where the contract was silent, exact test
commands and results (pass/fail counts), commit hash, anything left undone or
that a downstream ticket must know.
