"""Self-check, run inside the image:  python /app/selftest.py

1. Windows decoded one at a time equal the offline full-rollout conversion (what track_k1.py was verified on).
2. K1Stream output is continuous across windows, inside K1 limits, 50 Hz.
3. A prompt (in-process zenoh router) comes back as JointTrajectory windows; a bad prompt is ignored.
4. The web UI serves its page, validates prompts and reports the generator and robot state.
"""
import os
import sys
import threading
import time

import numpy as np
import zenoh

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import serve  # noqa: E402

gen = serve.Generator()

# 1. per-window decode == full decode
captured, inverse = {}, gen.model.motion_rep.inverse


def keep(*args, **kwargs):
    captured["geometry"] = inverse(*args, **kwargs)
    return captured["geometry"]


gen.model.motion_rep.inverse = keep
windows, stamps = [], [time.time()]
gen.run("hiphi_000", "frames_208", lambda text, qpos: (windows.append(qpos), stamps.append(time.time())))
gen.model.motion_rep.inverse = inverse
full = np.asarray(gen.converter.dict_to_qpos(captured["geometry"], device=gen.model.device, numpy=True)).reshape(-1, 36)
stream_qpos = np.concatenate(windows)
assert stream_qpos.shape == full.shape == (208, 36), (stream_qpos.shape, full.shape)
error = np.abs(stream_qpos - full).max()
assert error < 1e-3, f"windowed decode differs from full decode by {error}"
print(f"1 ok: 4 windows, max |windowed - full| = {error:.2e}, seconds per window {np.round(np.diff(stamps), 2)}")

# 2. K1 stream
stream = serve.K1Stream(gen.g1, gen.k1)
parts = [stream.push(w) for w in windows]
t, rows = np.concatenate([p[0] for p in parts]), np.concatenate([p[1] for p in parts])
assert len(stream.names) == 23 and rows.shape == (2 * 208 - 1, 30), rows.shape
assert np.allclose(np.diff(t), 1 / serve.HZ) and t[0] == 0
assert np.allclose(np.linalg.norm(rows[:, 3:7], axis=1), 1, atol=1e-6)
assert (rows[:, 7:] >= stream.lo - 1e-9).all() and (rows[:, 7:] <= stream.hi + 1e-9).all()
assert np.allclose(rows[::2, :3], full[:, :3], atol=1e-3), "50 Hz samples on the 25 fps grid must match the source"
step = np.abs(np.diff(rows[:, 7:], axis=0)).max()
assert step < 0.5, f"joint jump of {step} rad between 50 Hz frames"
print(f"2 ok: {rows.shape[0]} frames at 50 Hz, largest joint step {step:.3f} rad")

# 3. ROS 2 round trip through a zenoh router in this process
conf = zenoh.Config()
conf.insert_json5("mode", '"router"')
conf.insert_json5("listen/endpoints", '["tcp/127.0.0.1:17447"]')
conf.insert_json5("scouting/multicast/enabled", "false")
router = zenoh.open(conf)
os.environ.update(ROUTER_IP="127.0.0.1", ROUTER_PORT="17447", UI_PORT="18642")
from zenoh_ros2_sdk import ROS2Publisher, ROS2Subscriber, get_message_class as serve_classes  # noqa: E402

received = []
listener = ROS2Subscriber(topic="/motion_mamba/reference", msg_type="trajectory_msgs/msg/JointTrajectory",
                          callback=received.append, router_ip="127.0.0.1", router_port=17447)
prompt = ROS2Publisher(topic="/motion_mamba/prompt", msg_type="std_msgs/msg/String", router_ip="127.0.0.1", router_port=17447)


import json  # noqa: E402
import urllib.error  # noqa: E402
import urllib.request  # noqa: E402
from zenoh_ros2_sdk.utils import get_type_hash  # noqa: E402

# The hash rosidl generates for ai_sapiens_interfaces/msg/WbcLatent (install/.../msg/WbcLatent.json).
assert get_type_hash("ai_sapiens_interfaces/msg/WbcLatent", msg_definition=serve.WBC_LATENT, dependencies={
    "std_msgs/msg/Header": "builtin_interfaces/Time stamp\nstring frame_id\n",
    "builtin_interfaces/msg/Time": "int32 sec\nuint32 nanosec\n",
}) == "RIHS01_72a2889750dd0af2ae4752c334ccce0b0158a322e88df6c71d4b95a2461d87ea"
latent = ROS2Publisher(topic="/ai_sapiens/wbc/latent", msg_type="ai_sapiens_interfaces/msg/WbcLatent",
                       msg_definition=serve.WBC_LATENT, router_ip="127.0.0.1", router_port=17447)
UI = "http://127.0.0.1:18642"
web = {}


def post(body, kind="application/json"):
    request = urllib.request.Request(UI + "/api/prompt", data=body, headers={"Content-Type": kind})
    try:
        return urllib.request.urlopen(request).status
    except urllib.error.HTTPError as error:
        return error.code


def ask():
    time.sleep(5)
    Header = serve_classes("std_msgs/msg/Header")
    Time = serve_classes("builtin_interfaces/msg/Time")
    latent.publish(header=Header(stamp=Time(sec=1, nanosec=0), frame_id=""), sequence=1,
                   state="teleop_gear_sonic_motion", mode="IDLE", checkpoint="x@1", token=np.zeros(64, np.float32))
    web["page"] = urllib.request.urlopen(UI + "/").read()
    web["cases"] = json.load(urllib.request.urlopen(UI + "/api/cases"))
    web["bad"] = [post(b'{"case": "rm -rf /", "task": "frames_208"}'), post(b"case=hiphi_000", "text/plain"),
                  post(b"x" * 2000)]
    prompt.publish(data="rm -rf /")
    time.sleep(0.5)  # the web prompt must be the second request
    web["good"] = post(b'{"case": "hiphi_000", "task": "frames_208"}')
    time.sleep(1.0)
    web["state"] = json.load(urllib.request.urlopen(UI + "/api/state"))


threading.Thread(target=ask, daemon=True).start()
serve.serve(gen, max_requests=2)
time.sleep(2)
assert len(received) == 4, f"expected 4 windows, got {len(received)}"
first, last = received[0], received[-1]
assert list(first.joint_names) == serve.ROOT + stream.names
assert [len(m.points) for m in received] == [103, 104, 104, 104]
assert first.header.frame_id == "hiphi_000_frames_208#2"
assert np.allclose(np.asarray(first.points[0].positions), rows[0], atol=1e-6)
end = last.points[-1].time_from_start
assert abs(end.sec + end.nanosec * 1e-9 - t[-1]) < 1e-6
assert np.allclose(np.asarray(last.points[-1].positions), rows[-1], atol=1e-4)
print("3 ok: prompt -> 4 JointTrajectory windows over ROS 2, bad prompt ignored")

# 4. web UI: page, case list, prompt validation, state (generator and the robot's mode from WbcLatent)
assert b"Motion Mamba" in web["page"] and len(web["cases"]["cases"]) == 160
assert web["bad"] == [400, 400, 400] and web["good"] == 200, web
state = web["state"]
assert state["motion"]["id"] == "hiphi_000_frames_208#2" and state["motion"]["source"] == "web", state["motion"]
assert state["robot"]["mode"] == "IDLE" and state["robot"]["state"] == "teleop_gear_sonic_motion", state["robot"]
final = json.load(urllib.request.urlopen(UI + "/api/state"))
assert final["motion"]["done"] and len(final["motion"]["windows"]) == 4 and final["history"][0]["windows"] == 4
print("4 ok: web UI serves the page, rejects bad prompts, starts a motion and shows generator and robot state")
os._exit(0)  # zenoh sessions keep non-daemon threads alive
