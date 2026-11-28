import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
import rig  # noqa: E402,F401  (sets ROS_DOMAIN_ID before rclpy is used)

import pytest  # noqa: E402
import rclpy  # noqa: E402


@pytest.fixture(scope="session", autouse=True)
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.hookimpl(hookwrapper=True)
def pytest_runtest_makereport(item, call):
    outcome = yield
    rep = outcome.get_result()
    setattr(item, "rep_" + rep.when, rep)


@pytest.fixture
def make_rig(request):
    """Factory: make_rig(link_mode=..., node_params=..., sim_options=...)."""
    made = []

    def make(**kw):
        r = rig.Rig(**kw)
        made.append(r)
        return r

    yield make
    rep = getattr(request.node, "rep_call", None)
    if rep is not None and rep.failed:       # the node's own log explains most failures
        for r in made:
            print("---- romi_base log ----\n" + r.node_log()[-3000:])
            print("---- romi_sim stderr ----\n" + r.sim.stderr_text[-1500:])
    for r in made:
        try:
            r.close()
        except Exception:  # noqa: BLE001
            pass


@pytest.fixture
def robot(make_rig):
    return make_rig()
