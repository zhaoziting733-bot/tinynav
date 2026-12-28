"""Feed a planner output after the observation for its stamp was already sampled."""
import math
import importlib.util
from pathlib import Path
import sys
import numpy as np
from real_planner import generate, publish, SimulatorTracker, ROBOT, odom
from test_simulator_tracking import path, advance

spec = importlib.util.spec_from_file_location("old_preview", Path(__file__).parent / "old_tracker.py")
old = importlib.util.module_from_spec(spec)
sys.modules["old_preview"] = old
spec.loader.exec_module(old)
for label, cls in (("faef423",old.SimulatorTracker), ("current",SimulatorTracker)):
    outcomes = []
    for heading in (0, math.pi - .02, -math.pi + .01, 1.1):
        state = (5.6, -12.4, heading)
        traj, params = generate(state)
        for speed in (1/3, .5, 2/3):
            first = path(99.95,advance(state,speed,0.,-.05),speed,0.)
            sample = odom(100.,state)
            for j, (v, omega) in enumerate(params):
                tr = cls(ROBOT)
                assert tr.set_path(first,0)
                assert tr.set_odometry(sample,.05)
                assert np.allclose(tr.command(.05),(speed,0),atol=1e-9)
                tr.set_path(publish(100.,traj,j),.08)
                now = tr.command(.10)
                for tick in [.15,.20,.25,.3,.35]:
                    assert tr.command(tick)==now
                assert tr.command(.41)==(0.,0.)
                outcomes.append(max(abs(now[0]-v),abs(now[1]+omega)))
    misses=sum(int(x>1.e-8) for x in outcomes)
    print(label, len(outcomes), "transitions,",misses,"missed updated velocity, max error",max(outcomes))
    assert misses==0 if label=="current" else misses>0
