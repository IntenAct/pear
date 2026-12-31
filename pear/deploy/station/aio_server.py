"""PEAR's native task loop with a remote AIO station. No local service, cameras or GUI."""

import asyncio
import json
import os
import socket
import threading
import time
from collections import deque
from pathlib import Path
from uuid import uuid4

import aiohttp
import numpy as np
from omegaconf import OmegaConf

from .agent_loop.clients.health_checks import HealthChecks
from .agent_loop.clients.schemas import ModelEvent
from .agent_loop.config import ModelsConfig
from .agent_loop.messages import SystemPrompt
from .agent_loop.schemas import TurnEvent
from .control.joint.snapshot_checks import SnapshotCheck
from .control.robot import BaseRobot
from .control.robots.piper.config import CameraCrop
from .control.robots.piper.control_loop import HoldNotSettled
from .control.robots.piper.motion.kinematics import UnreachablePoseError
from .control.robots.piper.robot import PiperRobot
from .control.robots.yam.joint.grippers import GripperOutcome
from .control.schemas import ControlState, Observation, RobotStatus
from .gui.console.task_run import TaskRun
from .records.image_uploads import ImageUploads
from .records.task_events import TaskEventKind, TaskEvents
from .records.task_files import TaskFiles
from .task_server import UnreachableCallError, application, inference_process, parser, serve


class Device:
    """RemoteControlLoop adapter. The station is already enabled by the operator in AIO."""

    def __init__(self, link, control, tracking):
        self.tracking = tracking
        self.link, self.control = link, control
        self.done = threading.Event()
        self.report = None
        self.last_snapshot = None

    def call(self, op, **args):
        if op == "monitor":
            snap = self.link.call("monitor", duration=self.control.settle_window_s, tracking_error=self.tracking)
            self.last_snapshot = snap
            return snap
        if op == "snapshot":
            snap = self.link.call("snapshot")
            self.last_snapshot = snap
            return snap
        if op == "execute":
            kind = args.pop("kind")
            if kind not in ("move", "grippers"):
                raise ValueError("Only PEAR arm and gripper operations are supported")
            # AIO builds a new trajectory using its own limits and checks the held command and path.
            try:
                result = self.link.call("move", **args)
            except UnreachableCallError as exc:
                raise UnreachablePoseError(str(exc)) from None
            if result.get("retry"):
                raise HoldNotSettled("Hold not settled")
            snapshot, report = result["snapshot"], result["report"]
            self.last_snapshot = snapshot
            if kind == "grippers":
                arms = args["directions"]
                readings = report.get("grippers") or {next(iter(arms)): report}
                outcomes = {
                    a: GripperOutcome.RESISTANCE_DETECTED.value
                    if r["outcome"] == "resistance_detected"
                    else r["outcome"]
                    for a, r in readings.items()
                }
                samples = {
                    a: {k: r[k] for k in ("initial_opening", "final_opening", "force_n")} for a, r in readings.items()
                }
                self.report = (
                    snapshot["generation"],
                    dict(outcomes=outcomes, grippers=samples, updates_sent=report["updates_sent"]),
                )
            return snapshot
        if op == "gripper_report" and self.report and args["generation"] == self.report[0]:
            return self.report[1]
        raise ValueError(f"Unsupported device request {op}")

    def interrupt(self):
        # Never raise InterruptedError on operator stop so PiperRobot.stop() lets ModelCall.abort()
        # cancel the in-flight vLLM request and _reconcile_fault() persist the interrupted turn.
        if self.link.cancelled.is_set() or self.done.is_set():
            return self.last_snapshot or {"status": "HOLD", "fault": None, "generation": 0}
        try:
            return self.call("snapshot")
        except (OSError, RuntimeError):
            return self.last_snapshot or {"status": "FAULT", "fault": "Task connection closed", "generation": 0}

    def close(self):
        self.done.set()


class RemoteRobot(PiperRobot):
    """Keep PEAR's native pose conversion, paired proposal, rejection hints and result feedback."""

    open = BaseRobot.open

    def __init__(self, link, config):
        self.link = link
        self.number = 0
        self._last_hold_obs = None
        self._last_hold_check = 0.0
        self._last_hold_result = True
        site = link.site
        geometry = config.robot.geometry
        # AIO omits an identity right mount. A saved profile must not override it.
        for key, value in {"right_base_delta": [0.0] * 5, **site["geometry"]}.items():
            if key in geometry:
                geometry[key] = value
        # Sync AIO's authoritative camera dimensions, rotation and crop onto PEAR's camera entries.
        cam_cfgs = site.get("camera_configs") or {}
        role_by_name = {cam.name: cam.role for cam in self.CAMERAS}
        for cam in config.robot.cameras:
            # Match by canonical model name ("head", "left_wrist", "right_wrist") or role
            src = None
            for name, role in role_by_name.items():
                if cam.role == role and name in cam_cfgs:
                    src = cam_cfgs[name]
                    break
            if src is None:
                continue
            cam.width = int(src.get("width", 640))
            cam.height = int(src.get("height", 480))
            cam.rotate_deg = int(src.get("rotate_deg", 0))
            crop = src.get("crop")
            if crop is None:
                cam.crop = None
            elif isinstance(crop, (list, tuple)) and len(crop) == 4:
                cam.crop = OmegaConf.structured(
                    CameraCrop(x_offset=int(crop[0]), y_offset=int(crop[1]), width=int(crop[2]), height=int(crop[3]))
                )
        for arm, data in site["arms"].items():
            local = config.robot.arms[arm]
            # Respect stricter motion caps and tracking tolerances on either side of the link.
            limits = {}
            for field, values in data["limits"].items():
                bound = max if field == "lower_bounds" else min
                limits[field] = [bound(v, w) for v, w in zip(values, local.limits[field], strict=True)]
            local.merge_with({**data, "limits": limits})
        super().__init__(config, cameras=self)
        self.DRIVER_CLASS = self._connect
        self.is_simulated = site["backend"] == "simulated"

    def _connect(self, control, config):
        return Device(self.link, control, config.joint_limits().tracking_error)

    def status(self, *, with_snapshot: bool = False):
        if self.link.cancelled.is_set():
            snap = getattr(self._control_loop.client, "last_snapshot", None) if self._control_loop else None
            if with_snapshot:
                return {**(snap or {}), "status": RobotStatus.READY.value, "control_state": ControlState.HOLD}
            return {"status": RobotStatus.READY.value, "settled": True, "reached": True, "fault": None}
        try:
            return BaseRobot.status(self, with_snapshot=with_snapshot)
        except (OSError, RuntimeError) as exc:
            snap = getattr(self._control_loop.client, "last_snapshot", None) if self._control_loop else None
            if with_snapshot:
                return {
                    **(snap or {}),
                    "status": RobotStatus.FAULT.value,
                    "fault": str(exc),
                    "control_state": ControlState.FAULT,
                }
            return {"status": RobotStatus.FAULT.value, "settled": False, "reached": False, "fault": str(exc)}

    def is_holding(self, observation: Observation) -> bool:
        # Throttle remote 50 Hz ModelCall._monitor() polling to 5 Hz over WebSocket during VLM thinking.
        now = time.monotonic()
        if observation is self._last_hold_obs and now - self._last_hold_check < 0.2:
            return self._last_hold_result
        self._last_hold_obs = observation
        self._last_hold_check = now
        self._last_hold_result = super().is_holding(observation)
        return self._last_hold_result

    def _observe_for_grippers(self) -> Observation:
        # Gripper execution only needs the fresh control snapshot, avoiding a wasted 2.76 MiB RGB WS capture.
        with self._lifecycle_lock:
            session_id = self.session_id
            snapshot = self._control_loop.snapshot()
        SnapshotCheck.validate_snapshot(snapshot, self._control_config)
        if session_id != self.session_id:
            raise RuntimeError("Station session changed during observation")
        return {
            "observation_id": str(uuid4()),
            "session_id": session_id,
            "captured_monotonic_s": time.monotonic(),
            "joint_positions": SnapshotCheck.state_vector(snapshot),
            "images": {},
            "camera_timestamps": {},
            "control_snapshot": snapshot,
        }

    def read(self):
        frames = self.link.call("images")
        self.number += 1
        cameras = {cam.role: cam for cam in self.robot_config.cameras}
        result = {}
        for cam in self.CAMERAS:
            cfg = cameras[cam.role]
            h, w = int(getattr(cfg, "height", 480)), int(getattr(cfg, "width", 640))
            rgb = np.frombuffer(frames[cam.name], dtype=np.uint8).reshape(h, w, 3)
            rgb = np.rot90(rgb, -cfg.rotate_deg // 90)
            if crop := cfg.crop:
                rgb = rgb[crop.y_offset : crop.y_offset + crop.height, crop.x_offset : crop.x_offset + crop.width]
            result[cam.role] = dict(
                rgb=np.ascontiguousarray(rgb),
                received_monotonic_s=time.monotonic(),
                frame_number=self.number,
            )
        return result


class RemoteRun(TaskRun):
    def _start_turn(self):
        # Stay in the same native session, and always re-observe after resuming.
        self.console.link.checkpoint()
        return super()._start_turn()

    def _wait_ready_or_fault(self, timeout_s=2.0):
        deadline = time.monotonic() + timeout_s
        while True:
            status = self.console.robot_status()
            if status != RobotStatus.BUSY or self.console.link.cancelled.is_set() or time.monotonic() >= deadline:
                return status
            time.sleep(0.05)

    def serve(self, limit):
        """Keep a recoverable failed turn for PEAR's native manual resume path."""
        link = self.console.link
        while True:
            try:
                return self.run(link.cancelled, step_limit=limit)
            except RuntimeError as error:
                if (
                    link.cancelled.is_set()
                    or not self.resume_pending
                    or not self.session
                    or self.session.blocked_reason
                    or self._wait_ready_or_fault() != RobotStatus.READY
                ):
                    raise
                link.event(f"PEAR · {error}")
                link.pause_requested.set()
                link.checkpoint()


class TaskConsole:
    """TaskRun event sink and model factory for the AIO connection."""

    SETTLE_TIMEOUT_S = 10.0

    def __init__(self, link, config):
        self.link = link
        self.models_config = ModelsConfig.from_station_config(config)
        self.model = link.options.get("model", self.models_config.default_model)
        self.models_config.require(self.model)
        self.action_format = self.models_config.action_format(self.model)
        self.lock = threading.RLock()
        self.events = deque(maxlen=500)
        self.number = 0
        self.performance = None
        self.sent_chars = {}
        self.last_stream = 0.0
        self.robot = RemoteRobot(link, config)
        self.root = Path(config.run_dir) / "tasks"
        self.task_run = RemoteRun(self)
        self.task_run.task = dict(
            id=uuid4().hex,
            instruction=link.instruction,
            created=time.time(),
            model=self.model,
            model_label=self.models_config.models[self.model].label,
            images=[],
        )
        if self.robot.is_simulated:
            self.task_run.task["backend"] = "fake"
        files = self.task_run.files
        files.directory.mkdir(parents=True)
        references = link.options.get("references", [])
        if not isinstance(references, list) or len(references) > ImageUploads.MAX_TASK_IMAGES:
            raise ValueError("Choose up to four reference images")
        offered = self.models_config.models[self.model]
        supports_images = offered.client_type.supports_reference_images
        if references and not supports_images(HealthChecks.UNCHECKED_HEALTH):
            checks = HealthChecks(lambda model: self.new_client(model, "Connection check"))
            if not supports_images(checks.check(self.model)):
                raise ValueError("This PEAR policy does not accept reference images")
        for index, name in enumerate(references):
            data, (width, height) = ImageUploads.normalize(link.call("reference", index=index))
            uid = uuid4().hex
            path = files.reference_image_path(uid)
            path.write_bytes(data)
            self.task_run.task["images"].append(
                dict(id=uid, name=Path(name).name[:255], file=path.name, width=width, height=height)
            )
        if effort := getattr(offered.client_type, "REASONING_EFFORT", None):
            self.task_run.task["reasoning_effort"] = effort
        TaskFiles.write_json(files.task_path, self.task_run.task)
        self.emit(TaskEventKind.TASK, self.task_run.task)

    def robot_status(self):
        return self.robot.status()["status"]

    def new_client(self, model, instruction):
        prompt = SystemPrompt.render(instruction, self.action_format)
        return self.models_config.models[model].new_client(prompt)

    def set_phase(self, phase):
        self.link.event(phase.value, section="phase")

    def publish_output(self, kind, data):
        """Mirror the native turn to AIO without forwarding observations or prompts."""
        if kind == TaskEventKind.TURN_STARTED:
            self.sent_chars.clear()
            self.last_stream = 0.0
            self.link.event(f"Turn {data['turn_number']}", section="turn")
        elif kind in (
            ModelEvent.REASONING_DELTA,
            ModelEvent.ANSWER_DELTA,
            TurnEvent.MODEL_OUTPUT,
            TaskEventKind.MODEL_TEXT,
        ):
            # Send only the new text, at most ten updates per second while streaming.
            # A final output also covers non-streaming clients and the last partial batch.
            if kind in (ModelEvent.REASONING_DELTA, ModelEvent.ANSWER_DELTA):
                now = time.monotonic()
                if now - self.last_stream < 0.1:
                    return
                self.last_stream = now
                data = self.task_run.streamed_text
            for part in ("reasoning", "answer"):
                text = data.get(part) or ""
                start = self.sent_chars.get(part, 0)
                if len(text) > start:
                    self.link.event(text[start:], section=part + "_delta")
                    self.sent_chars[part] = len(text)
            if kind == TurnEvent.MODEL_OUTPUT and self.performance:
                self.link.event(json.dumps(self.performance), section="performance")
        elif kind == ModelEvent.NOTICE:
            self.link.event(data["message"], section="notice")
        elif kind == ModelEvent.USAGE:
            prompt_tok = data.get("prompt_tokens")
            limit_tok = data.get("context_limit")
            if prompt_tok is not None and limit_tok:
                pct = 100.0 * prompt_tok / limit_tok
                self.link.event(f"Context · {prompt_tok:,} / {limit_tok:,} ({pct:.0f}%)", section="notice")
        elif kind == TurnEvent.DIAGNOSTIC:
            msg = data.get("message") or json.dumps(data, ensure_ascii=False)
            self.link.event(msg, section="notice")
        elif kind in (TaskRun.RESUME_CONTEXT_EVENT, TaskRun.INTERRUPTED_EVENT):
            msg = data.get("message") or data.get("reason") or str(kind)
            self.link.event(msg, section="notice")
        elif kind in (TurnEvent.ACTION, TaskEventKind.EXECUTION):
            self.link.event(json.dumps(data, ensure_ascii=False), section=str(kind))

    def emit(self, kind, data, *, is_saved=True):
        with self.lock:
            self.number += 1
            payload = dict(data) if isinstance(data, dict) else data
            active_turn = getattr(self.task_run, "active_turn", None)
            if isinstance(payload, dict) and isinstance(active_turn, dict):
                for key in ("turn_number", "attempt"):
                    if key in active_turn and key not in payload:
                        payload[key] = active_turn[key]
            event = dict(
                id=self.number,
                type=str(kind),
                data=payload,
                time=time.time(),
                monotonic_s=time.monotonic(),
                task_id=self.task_run.task["id"],
            )
            if is_saved:
                TaskEvents(self.task_run.files.events_path).append(event)
            self.events.append(event)
            self.publish_output(kind, payload)
            return event


def run(link, config):
    limit = link.options.get("steps", 0)
    if type(limit) is not int or limit < 0:
        raise ValueError("Invalid PEAR step limit")
    console = TaskConsole(link, config)
    with console.robot:
        try:
            console.task_run.serve(limit)
        finally:
            console.task_run.close_session()
            console.emit(TaskEventKind.TASK_END, dict(steps=console.task_run.total_steps))


async def check_endpoint(client, directory):
    headers = {}
    if client.get("api_key_file"):
        key = (Path(directory) / client.api_key_file).read_text().strip()
        headers["Authorization"] = f"Bearer {key}"
    async with aiohttp.ClientSession(timeout=aiohttp.ClientTimeout(total=10)) as session:
        async with session.get(client.base_url.rstrip("/") + "/models", headers=headers, allow_redirects=False) as r:
            if r.status != 200 or client.model not in {m["id"] for m in (await r.json())["data"]}:
                raise ValueError("PEAR model not available at this endpoint")


def main():
    cli = parser("PEAR", 19001)
    cli.add_argument("--config", type=Path, default=Path("piper_station.yaml"))
    source = cli.add_mutually_exclusive_group()
    source.add_argument("--api-base", help="override the default client's OpenAI-compatible base URL")
    source.add_argument("--serve-local", action="store_true", help="start PEAR's Qwen deployment recipe")
    cli.add_argument("--model", help="override the served model name")
    args = cli.parse_args()
    path = args.config
    if path == Path("piper_station.yaml") and not path.exists():
        path = PiperRobot.CONFIG_PATH.with_name("station.example.yaml")
    config = PiperRobot.load_config(path, [])
    client = config.models[config.default_model].client
    if args.serve_local:
        port = int(os.getenv("PORT", "8000"))
        client.base_url = f"http://127.0.0.1:{port}/v1"
        client.pop("api_key_file", None)
    elif args.api_base:
        if not args.managed or args.api_base.rstrip("/") != client.base_url.rstrip("/"):
            client.pop("api_key_file", None)
        client.base_url = args.api_base
    if args.model:
        client.model = args.model
    # Validate model configuration eagerly at startup instead of waiting for the first task.
    ModelsConfig.from_station_config(config)
    defaults = dict(
        model=config.default_model,
        models=list(config.models),
        steps=0,
        name=client.get("model", config.default_model),
    )

    async def inference(app):
        if not args.serve_local:
            await check_endpoint(client, config.config_dir)
            yield
            return
        with socket.socket() as sock:
            sock.bind(("127.0.0.1", port))
        work_dir = Path(os.getenv("WORK_DIR", str(Path(".station").resolve())))
        env = dict(os.environ, WORK_DIR=str(work_dir), NAME=client.model, PORT=str(port))
        env.setdefault("RUN", str(work_dir / "runs/server"))
        recipe = "examples/models/qwen3_8_27b_pear/deploy/run_server.sh"
        async with inference_process(app, "bash", recipe, "server.host=127.0.0.1", env=env) as proc:
            async with asyncio.timeout(1800):
                while proc.returncode is None:
                    try:
                        await check_endpoint(client, config.config_dir)
                        break
                    except (aiohttp.ClientError, TimeoutError, ValueError):
                        await asyncio.sleep(1)
                else:
                    raise RuntimeError("PEAR inference failed to start")
            yield

    app = application("pear", run, config, defaults, can_pause=True)
    if args.serve_local or args.managed:
        app.cleanup_ctx.append(inference)
    serve(app, args)


if __name__ == "__main__":
    main()
