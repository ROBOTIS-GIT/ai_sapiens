"""Motion Mamba 2.0 -> AI Sapiens K1 joint reference over ROS 2 (rmw_zenoh, via zenoh-ros2-sdk).

Subscribes  /motion_mamba/prompt     std_msgs/msg/String
              "<case_id> <task>", e.g. "hiphi_102 frames_468" (a cached benchmark prompt schedule), or
              free text as JSON: {"prompts": ["wave with the right hand", ...], "windows": 3}
              (each prompt lasts "windows" x 2.08 s; needs the text encoder, see LLAMA below)
Publishes   /motion_mamba/reference  trajectory_msgs/msg/JointTrajectory
              One message per generated window (2.08 s), sent as soon as the window is decoded.
              header.frame_id   "<case_id>_<task>#<n>": a new id is a new motion, drop the old buffer
              joint_names       root_x root_y root_z root_qw root_qx root_qy root_qz + the 23 K1 joints
              points            50 Hz; time_from_start counts from the start of the motion, so the
                                receiver needs no clock shared with this host

Web UI     http://<UI_BIND>:<UI_PORT>/   pick a cached prompt schedule, send it, watch the generator and
              (from /ai_sapiens/wbc/latent) the sim2real state and mode. No login: bind it to a private
              address (UI_BIND); anyone who reaches the port can start a motion on a robot in the motion state.
LOCAL_ROUTER=1 opens a zenoh router in this process (trying the UI without a robot).

shortcut: the root pose rides as seven pseudo joints of a standard message, so nothing has to be built
on the robot yet; give it a message of its own in ai_sapiens_interfaces when the sim2real receiver exists.
Free text needs the LLM2Vec text encoder: Llama-3-8B-Instruct mounted at LLAMA and the two McGill-NLP
adapters in the Hugging Face cache at HF_HUB (about 14 GB more GPU memory, 30 s more start-up). Without
them only the cached prompts work. Free-text motions start from benchmark case INITIAL's standing
history and have no end goal.
shortcut: free text uses one fixed noise seed, so the same prompts give the same motion.
"""
import glob
import http.server
import importlib
import inspect
import json
import os
import queue
import random
import threading
import time
from pathlib import Path

import mujoco
import numpy as np
import torch
from scipy.spatial.transform import Rotation as R, Slerp

from benchmarks import rollout
from benchmarks.evaluate import assets_for
from motion_mamba2.model import decoder_history
from motion_mamba2.model.checkpoint import load_environment, load_model
from motion_mamba2.model.configuration import read_config
from motion_mamba2.model.inference_runtime import configure_acceleration
from motion_mamba2.model.mujoco_export import MujocoQposConverter

PATHS = os.environ.get("MM2_PATHS", "/app/paths.env")
K1_XML = os.environ.get("K1_XML", "/k1_description/mujoco/k1_rev2/k1.xml")
DOMAIN = os.environ.get("MM2_DOMAIN", "hiphi")
LLAMA, HF_HUB = os.environ.get("LLAMA", "/llama"), os.environ.get("HF_HUB", "/hub")
INITIAL, SEED = "hiphi_000", 20261208
# One motion is at most 3000 frames (60 s) on the receiver: 28 windows of 2.08 s.
MAX_PROMPTS, MAX_CHARS, MAX_WINDOWS = 8, 200, 28
# ai_sapiens_interfaces/msg/WbcLatent (selftest.py checks its type hash against the ROS 2 build's).
WBC_LATENT = "std_msgs/Header header\nuint32 sequence\nstring state\nstring mode\nstring checkpoint\nfloat32[] token\n"
LOCK = threading.Lock()
# What the web UI shows; written by the generation loop and the ROS callbacks under LOCK.
STATE = dict(status="loading the model", router="", queued=0, motion=None, history=[], robot=None, started=time.time())
ROOT = ["root_x", "root_y", "root_z", "root_qw", "root_qx", "root_qy", "root_qz"]
HZ = 50


def hinge_names(m):
    return [m.joint(i).name for i in range(m.njnt) if m.jnt_type[i] == mujoco.mjtJoint.mjJNT_HINGE]


class K1Stream:
    """G1 qpos windows (25 fps) -> K1 rows [root pos 3, root quat wxyz 4, joints 23] at 50 Hz.

    shortcut: joints are copied by name (K1 and G1 share joint names, axes and zero pose; G1's waist
    roll/pitch and wrist pitch/yaw have no K1 joint and are dropped) and clipped to K1 limits. Feet
    slide a little in the reference; use an IK retarget when foot or hand placement matters.
    """

    def __init__(self, g1, k1):
        g1_names, self.names = hinge_names(g1), hinge_names(k1)
        self.cols = [7 + g1_names.index(n) for n in self.names]
        hinge = k1.jnt_type == mujoco.mjtJoint.mjJNT_HINGE
        self.lo, self.hi = k1.jnt_range[hinge, 0], k1.jnt_range[hinge, 1]
        self.last, self.count = None, 0

    def push(self, qpos):
        """One window in, (times from motion start, rows) out; continuous across windows."""
        first = self.last is None
        x = qpos if first else np.concatenate([self.last[None], qpos])
        self.last = qpos[-1]
        t25 = np.arange(len(x)) / 25.0
        t50 = np.arange(0 if first else 1, 2 * len(x) - 1) / HZ
        lin = lambda cols: np.stack([np.interp(t50, t25, x[:, c]) for c in cols], 1)
        quat = Slerp(t25, R.from_quat(x[:, [4, 5, 6, 3]]))(t50).as_quat()[:, [3, 0, 1, 2]]
        rows = np.concatenate([lin(range(3)), quat, np.clip(lin(self.cols), self.lo, self.hi)], 1)
        t = (self.count + np.arange(len(rows))) / HZ
        self.count += len(rows)
        return t, rows


class Generator:
    def __init__(self):
        values = load_environment(PATHS)
        settings, self.inference = read_config("configs/benchmarks.yaml"), read_config("configs/inference.yaml")
        self.spec, self.data, self.cases, self.features = assets_for(DOMAIN, settings, Path("benchmarks/benchmark_assets"))
        self.model, self.client, _ = load_model(paths=PATHS, device=self.inference["device"], minimal_baseline=False)
        configure_acceleration(self.client, self.inference)
        self.converter = MujocoQposConverter(self.model.motion_rep.skeleton)
        self.schedule = importlib.import_module("benchmarks." + DOMAIN).schedule
        self.g1 = mujoco.MjModel.from_xml_path(str(Path(values["MM2_SKELETON_PATH"]) / "xml/g1.xml"))
        self.k1 = mujoco.MjModel.from_xml_path(K1_XML)
        self.case_index = {c["case_id"]: i for i, c in enumerate(self.cases)}
        self.encoder = None
        if Path(LLAMA, "config.json").exists():
            from motion_mamba2.model.text_encoder import ExactMotionMamba2TextEncoder
            adapter = lambda name: glob.glob(f"{HF_HUB}/models--McGill-NLP--LLM2Vec-Meta-Llama-3-8B-Instruct-{name}/snapshots/*")[0]
            self.encoder = ExactMotionMamba2TextEncoder(
                base_mirror=LLAMA, mntp_adapter=adapter("mntp"), supervised_adapter=adapter("mntp-supervised"), device="cuda:0")

    def parse(self, request):
        """A request -> (label, one text per window, (case_id, task) or None for free text); ValueError if unusable."""
        if request.lstrip().startswith("{"):
            if self.encoder is None:
                raise ValueError("free text needs the text encoder (LLAMA is not mounted)")
            try:
                body = json.loads(request)
                prompts, windows = [str(p).strip() for p in body["prompts"]], int(body.get("windows", 3))
            except (KeyError, TypeError) as error:
                raise ValueError(f"bad free-text request: {error!r}")
            prompts = [p for p in prompts if p]
            if not 1 <= len(prompts) <= MAX_PROMPTS or max(map(len, prompts)) > MAX_CHARS or \
                    windows < 1 or len(prompts) * windows > MAX_WINDOWS:
                raise ValueError(f"want 1-{MAX_PROMPTS} prompts of at most {MAX_CHARS} characters and at most "
                                 f"{MAX_WINDOWS} windows in total")
            return "text", [p for p in prompts for _ in range(windows)], None
        parts = request.split()
        if len(parts) != 2 or parts[0] not in self.case_index or parts[1] not in self.spec["tasks"]:
            raise ValueError(f"unknown request {request!r}: want '<case_id> <task>', tasks {list(self.spec['tasks'])}")
        texts = self.schedule(self.spec, parts[1], self.cases[self.case_index[parts[0]]])[1]
        return f"{parts[0]}_{parts[1]}", texts, (parts[0], parts[1])

    def run_text(self, texts, on_window):
        """Like run, for any text: encoded here, no end goal, starting from case INITIAL's history."""
        model, client, device = self.model, self.client, self.model.device
        frames = len(texts) * 52
        text = {s: torch.as_tensor(self.features[s] if s in self.features else self.encoder(s)[0].float().cpu().numpy(),
                                   dtype=torch.float32, device=device).reshape(1, 1, 4096) for s in set(texts)}
        history = torch.as_tensor(self.data["initial_physical"][self.case_index[INITIAL]], dtype=torch.float32, device=device)[None]
        observed = history.new_zeros(1, frames, 414)
        text_mask = torch.ones(1, 1, dtype=torch.bool, device=device)
        heading = torch.atan2(history[:, -1, 4], history[:, -1, 3])
        original, decode, done, started = model._generate_window, decoder_history.decode_committed_window, [], [0]
        signature = inspect.signature(original)

        def window(*args, **kwargs):  # the rollout takes one text for all windows: swap in each window's own
            bound = signature.bind(*args, **kwargs)
            bound.apply_defaults()
            bound.arguments["text_feat"], bound.arguments["text_pad_mask"] = text[texts[started[0]]], text_mask
            started[0] += 1
            return original(*bound.args, **bound.kwargs)

        def per_window(model_, world, previous=None, *, valid_frames=None):
            explicit, previous = decode(model_, world, previous, valid_frames=valid_frames)
            geometry = model_.motion_rep.inverse(explicit, is_normalized=True)
            qpos = np.asarray(self.converter.dict_to_qpos(geometry, device=device, numpy=True)).reshape(-1, 36)
            if not np.isfinite(qpos).all():
                raise ValueError("generated window is not finite")
            on_window(texts[len(done)], qpos)
            done.append(1)
            return explicit, previous

        random.seed(SEED)
        np.random.seed(SEED)
        torch.manual_seed(SEED)
        torch.cuda.manual_seed_all(SEED)
        model._generate_window, decoder_history.decode_committed_window = window, per_window
        try:
            with torch.inference_mode():
                client.reset_memory()
                valid = torch.ones(1, 24, dtype=torch.bool, device=device)
                hybrid, _ = model.hybrid.get_hybrid_motion_from_explicit(model.motion_rep.normalize(history), valid.sum(1), valid)
                client.controller.prime_accepted_history(hybrid, text_feat=text[texts[0]], text_pad_mask=text_mask,
                                                         first_heading_angle=heading)
                decoder_history.generate_with_committed_decode(
                    model, [texts[0]], frames, decoder_prefix=hybrid[:, -52 // model.num_frames_per_token:],
                    num_denoising_steps=self.inference["denoising_steps"],
                    pad_mask=torch.ones(1, frames, dtype=torch.bool, device=device), first_heading_angle=heading,
                    motion_mask=torch.zeros_like(observed), observed_motion=observed,
                    cfg_weight=(self.inference["cfg_text"], self.inference["cfg_constraint"]), crop_history_length=0,
                    text_feat=text[texts[0]], text_pad_mask=text_mask, progress_bar=lambda x: x)
        finally:
            model._generate_window, decoder_history.decode_committed_window = original, decode

    def run(self, case_id, task, on_window):
        """Generate one motion; on_window(text, g1_qpos (frames, 36)) fires as each window is decoded."""
        index = self.case_index[case_id]
        case = self.cases[index]
        _, texts = self.schedule(self.spec, task, case)
        decode, done = decoder_history.decode_committed_window, []

        def per_window(model, world, previous=None, *, valid_frames=None):
            explicit, previous = decode(model, world, previous, valid_frames=valid_frames)
            geometry = model.motion_rep.inverse(explicit, is_normalized=True)
            qpos = np.asarray(self.converter.dict_to_qpos(geometry, device=model.device, numpy=True)).reshape(-1, 36)
            if not np.isfinite(qpos).all():
                raise ValueError("generated window is not finite")
            on_window(texts[len(done)], qpos)
            done.append(1)
            return explicit, previous

        decoder_history.decode_committed_window = per_window
        try:
            rollout.generate(
                self.model, self.client, self.data["initial_physical"][index],
                self.data["goal_coordinate_indices"][index], self.data["goal_physical_values"][index],
                texts, self.features, case["noise_seeds"][0], steps=self.inference["denoising_steps"],
                cfg=(self.inference["cfg_text"], self.inference["cfg_constraint"]))
        finally:
            decoder_history.decode_committed_window = decode


def update(**values):
    with LOCK:
        STATE.update(values)


def start_ui(gen, requests):
    """The page and its three endpoints; prompts join the same queue as the ROS topic's."""
    page = (Path(__file__).parent / "ui.html").read_bytes()
    cases = json.dumps(dict(
        tasks=list(gen.spec["tasks"]), free=gen.encoder is not None, max_windows=MAX_WINDOWS,
        cases=[dict(id=c["case_id"], texts={t: gen.schedule(gen.spec, t, c)[1] for t in gen.spec["tasks"]})
               for c in gen.cases])).encode()

    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def reply(self, code, body, kind="application/json"):
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/":
                self.reply(200, page, "text/html; charset=utf-8")
            elif self.path == "/api/cases":
                self.reply(200, cases)
            elif self.path == "/api/state":
                with LOCK:
                    body = json.dumps(dict(STATE, now=time.time(), queued=requests.qsize()))
                self.reply(200, body.encode())
            else:
                self.reply(404, b"{}")

        def do_POST(self):
            # JSON only: a form on some other web page cannot post this without a preflight we never grant.
            length = int(self.headers.get("Content-Length") or 0)
            if self.path != "/api/prompt" or self.headers.get("Content-Type") != "application/json" or length > 4000:
                return self.reply(400, b'{"error": "POST /api/prompt with a small JSON body"}')
            try:
                body = json.loads(self.rfile.read(length))
                request = json.dumps(body) if "prompts" in body else f"{body['case']} {body['task']}"
                gen.parse(request)
            except (ValueError, KeyError, TypeError) as error:
                return self.reply(400, json.dumps(dict(error=str(error))).encode())
            if requests.qsize() >= 3:
                return self.reply(429, b'{"error": "three motions are already waiting"}')
            requests.put((request, "web"))
            self.reply(200, b'{"ok": true}')

    address = (os.environ.get("UI_BIND", "127.0.0.1"), int(os.environ.get("UI_PORT", "8642")))
    server = http.server.ThreadingHTTPServer(address, Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f"web UI on http://{address[0]}:{address[1]}/", flush=True)


def serve(gen, max_requests=None):
    router = dict(router_ip=os.environ.get("ROUTER_IP", "127.0.0.1"), router_port=int(os.environ.get("ROUTER_PORT", "7447")))
    requests = queue.Queue()
    update(status="connecting to the router", router=f"{router['router_ip']}:{router['router_port']}")
    start_ui(gen, requests)
    if os.environ.get("LOCAL_ROUTER") == "1":
        import zenoh
        conf = zenoh.Config()
        conf.insert_json5("mode", '"router"')
        conf.insert_json5("listen/endpoints", f'["tcp/0.0.0.0:{router["router_port"]}"]')
        local_router = zenoh.open(conf)  # noqa: F841  kept open for the life of the process
    from zenoh_ros2_sdk import ROS2Publisher, ROS2Subscriber, get_message_class

    while True:  # client mode cannot open without the router: wait for the robot instead of dying
        try:
            pub = ROS2Publisher(topic="/motion_mamba/reference", msg_type="trajectory_msgs/msg/JointTrajectory",
                                node_name="motion_mamba_gen", **router)
            break
        except Exception as error:
            print(f"router not reachable, retrying: {str(error)[:120]}", flush=True)
            time.sleep(2)
    sub = ROS2Subscriber(topic="/motion_mamba/prompt", msg_type="std_msgs/msg/String",
                         callback=lambda m: requests.put((m.data, "ros")), node_name="motion_mamba_gen", **router)
    # sim2real's per-step token: which state runs and whether it is in IDLE or MOTION.
    robot = ROS2Subscriber(
        topic=os.environ.get("LATENT_TOPIC", "/ai_sapiens/wbc/latent"), msg_type="ai_sapiens_interfaces/msg/WbcLatent",
        msg_definition=WBC_LATENT, node_name="motion_mamba_gen", **router,
        callback=lambda m: update(robot=dict(state=m.state, mode=m.mode, at=time.time())))
    Header, Time = get_message_class("std_msgs/msg/Header"), get_message_class("builtin_interfaces/msg/Time")
    Point = get_message_class("trajectory_msgs/msg/JointTrajectoryPoint")
    Duration = get_message_class("builtin_interfaces/msg/Duration")
    empty = np.zeros(0)
    print(f"ready: router {router['router_ip']}:{router['router_port']}, {len(gen.cases)} {DOMAIN} cases", flush=True)
    served = 0
    while max_requests is None or served < max_requests:
        update(status="idle")
        request, source = requests.get()
        served += 1
        try:
            label, texts, cached = gen.parse(request)
        except ValueError as error:
            print(error, flush=True)
            continue
        stream, name, clock = K1Stream(gen.g1, gen.k1), f"{label}#{served}", [time.time()]
        motion = dict(id=name, source=source, texts=texts, requested=clock[0], windows=[], error=None, done=False)
        update(status="generating", motion=motion)

        def publish(text, qpos):
            t, rows = stream.push(qpos)
            now = time.time()
            pub.publish(
                header=Header(stamp=Time(sec=int(now), nanosec=int(now % 1 * 1e9)), frame_id=name),
                joint_names=ROOT + stream.names,
                points=[Point(positions=row, velocities=empty, accelerations=empty, effort=empty,
                              time_from_start=Duration(sec=int(s), nanosec=int(round(s % 1 * 1e9))))
                        for s, row in zip(t, rows)])
            print(f"{name} {t[0]:6.2f}-{t[-1]:6.2f} s  generated in {now - clock[0]:.2f} s  {text}", flush=True)
            with LOCK:
                motion["windows"].append(dict(start=float(t[0]), end=float(t[-1]), seconds=now - clock[0], at=now))
            clock[0] = now

        try:
            gen.run(*cached, publish) if cached else gen.run_text(texts, publish)
        except Exception as error:  # keep serving: one bad rollout must not take the service down
            print(f"{name} failed: {error!r}", flush=True)
            motion["error"] = repr(error)
        with LOCK:
            motion["done"] = True
            STATE["history"] = ([dict(id=name, source=source, windows=len(motion["windows"]), error=motion["error"],
                                      seconds=sum(w["seconds"] for w in motion["windows"]))] + STATE["history"])[:8]
    sub.close()
    robot.close()
    pub.close()


if __name__ == "__main__":
    serve(Generator())
