---
status: pending
---

# Chained moves should not stop between them

Found when the planner (sprint 001, ticket 006) merged.

Use case UC-004 and specification section 4 say chained moves run back to
back without stopping, with velocities joined. The planner request API
(`MoveX`, `WheelsX`) has no end velocity, and the planner ends every move
profile at rest. A chained move therefore starts from the previous move's
tail velocity, which is always zero: chaining queues moves, but the robot
stops between them.

The wire protocol and the firmware already support joining at speed (`SEG`
end velocities). The gap is on the Pi: either the request needs an end
velocity, or the planner must blend a move into the next one when the next
one is already queued (look-ahead).

Decide which, then implement and test against the simulated robot's ground
truth: a two-move path whose speed never drops to zero at the join.
