"""UC-009: an autonomous program on the robot. A small rclpy program run INSIDE the
robot container (next to romi_base): claim, drive 0.3 m, turn 90 degrees, release.
Prints one JSON line with the results; the host test judges the truth."""
import json
import math
import sys

sys.path.insert(0, "/work/tests/e2e/lib")
import rclpy  # noqa: E402

from e2e import DONE, Stack, move_goal  # noqa: E402
from romi_interfaces.action import Move  # noqa: E402


def main() -> int:
    rclpy.init()
    s = Stack("romi_autonomous_program")
    try:
        s.wait_connected()
        tok = s.keep_claim("autonomous-program", lease=4.0)
        out = []
        for kw in (dict(distance=0.3, cruise=0.2), dict(rotation=math.pi / 2, cruise=0.15)):
            gh, _ = s.goal(Move, "/romi/move", move_goal(tok, **kw))
            _, res = s.result(gh, 60)
            out.append(int(res.reason))
        s.drop_claims()
        print(json.dumps({"reasons": out, "ok": all(r == DONE for r in out)}))
        return 0 if all(r == DONE for r in out) else 1
    finally:
        s.close()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
