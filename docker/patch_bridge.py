#!/usr/bin/env python3
"""Build-time edits of the (third-party) carla ros-bridge 0.9.11 inside the image:
pace the synchronous-mode tick loop to wall-clock real time (factor OSRR_REALTIME_FACTOR, default 1.0;
0 disables). Without it the off-screen CARLA 0.9.15 server ticks ~12x faster than real time, so the
20 Hz (sim-time) planner and the controller cannot keep up."""
import sys
p = sys.argv[1]
s = open(p).read()
old = "            frame = self.carla_world.tick()\n"
new = ("            _rt = float(os.environ.get('OSRR_REALTIME_FACTOR', '1.0'))\n"
       "            if _rt > 0:\n"
       "                _dt = self.parameters['fixed_delta_seconds'] / _rt\n"
       "                _now = time.time()\n"
       "                _nxt = getattr(self, '_osrr_next_tick', _now)\n"
       "                if _nxt > _now:\n"
       "                    time.sleep(_nxt - _now)\n"
       "                self._osrr_next_tick = max(_nxt, _now - 0.5) + _dt\n"
       "            frame = self.carla_world.tick()\n")
assert s.count(old) == 1, "tick line not found"
s = s.replace(old, new)
if "\nimport time\n" not in s:
    s = s.replace("import os\n", "import os\nimport time\n", 1)
assert "\nimport os\n" in s
open(p, "w").write(s)
print("patched", p)
