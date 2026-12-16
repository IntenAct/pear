"""Explicit return to zero before launching the console. Never used by a service restart."""

import sys

from pear.deploy.station.control.robot import ActionMode
from pear.deploy.station.control.robots.piper.hardware.arm_state import FeedbackError, actuator_codes, bounded_hold
from pear.deploy.station.control.robots.piper.hardware.rest import folded_sides, recovery_targets
from pear.deploy.station.control.robots.piper.layout import BOTH_ARMS, LAYOUT
from pear.deploy.station.control.robots.piper.motion.collision import CollisionChecker
from pear.deploy.station.control.robots.piper.motion.planning import PiperPlanning
from pear.deploy.station.control.robots.piper.robot import PiperRobot
from pear.deploy.station.control.robots.piper.service.protocol import Connection, fingerprint, socket_path


def check_motor_state(status):
    allowed = {"disabled", "enabled"}
    if status["state"] == "MONITORING":
        # A restarted service can take over fully enabled CAN/J drives on the first control request.
        allowed.add("unowned")
    motors = status["motors"]
    if any(motors.get(side) not in allowed for side in LAYOUT.arms):
        raise RuntimeError(f"Unconfirmed actuator state: {motors}")


def startup_plan(control, cfg, reader, *, claimed):
    """Check the recovery targets and projected Home trajectory before the first actuator request."""
    status = reader.call("get_status")
    expected_id = reader.config_id if claimed else fingerprint(control, cfg)
    if status["config_id"] != expected_id:
        raise ValueError("Service configuration mismatch")
    if status["control_claimed"] != claimed or status["fault"] or status["state"] not in ("MONITORING", "HOLD"):
        raise RuntimeError(status["fault"] or "Service busy or not ready for Home")
    check_motor_state(status)
    feedback = reader.call("get_state")
    positions = {side: feedback[side]["position"] for side in LAYOUT.arms}
    recovery = list(folded_sides(positions))
    if recovery and status["state"] != "MONITORING":
        raise RuntimeError("Folded-stop recovery requires monitoring before ordinary control")
    # A claimed client already validated this configuration before taking the lease.
    result = {
        "service_id": status["id"],
        "motors": status["motors"],
        "before": positions.copy(),
        "recover_sides": recovery,
        "recovery_targets": {},
        "home": {side: cfg.home.arm_pose(side) for side in LAYOUT.arms},
        "motion_blockers": [] if claimed else cfg.motion_blockers(),
        "unmodeled_wrist_cameras": cfg.geometry.unmodeled_wrist_cameras,
    }
    blockers = result["motion_blockers"]
    try:
        if recovery:
            checker = CollisionChecker(cfg.geometry)
            side = BOTH_ARMS if len(recovery) == 2 else recovery[0]
            result["recovery_targets"] = recovery_targets(cfg, side, positions, checker)
            positions.update(result["recovery_targets"])
        targets = bounded_hold(positions, cfg.joint_limits())
        if not blockers:
            # The actual held targets and the measured path are checked again by robot.home().
            observation = {
                "joint_positions": LAYOUT.join(positions),
                "control_snapshot": {"arms": feedback, "targets": targets},
            }
            plan, _ = PiperPlanning.checked_home(control, cfg, observation, BOTH_ARMS, True)
            result["home_seconds_estimate"] = plan["operation_seconds_estimate"]
    except (ValueError, FeedbackError) as exc:
        if str(exc) not in blockers:
            blockers.append(str(exc))
    return result


class StartupRobot(PiperRobot):
    """Keep the same heartbeat and command connection through recovery, enable and Home."""

    startup_id: str

    def _connect(self, control, config):
        client = super()._connect(control, config)
        try:
            plan = startup_plan(control, config, client, claimed=True)
            if plan["service_id"] != self.startup_id:
                raise RuntimeError("The hardware service changed before startup")
            if plan["motion_blockers"]:
                raise RuntimeError("\n".join(plan["motion_blockers"]))
            print("[PiPER] Startup checks passed. Preparing both arms for Home.", file=sys.stderr, flush=True)
            if recovery := plan["recover_sides"]:
                side = BOTH_ARMS if len(recovery) == 2 else recovery[0]
                print(f"[PiPER] Recovering {' and '.join(recovery)}", file=sys.stderr, flush=True)
                report = client.call("recover_rest", side=side, confirm=True)
                if report["side"] != side or report["phase"] != "complete":
                    raise RuntimeError(f"{side}: incomplete rest recovery")
            return client
        except BaseException:
            client.close()
            raise


def start_station(config, *, execute, start_service, launch_gui):
    robot = StartupRobot(config, action_mode=ActionMode.JOINT)
    cfg = robot.robot_config
    path = socket_path(cfg.hardware_service)
    if not execute:
        with Connection(path) as reader:
            return {"dry_run": True, **startup_plan(robot.control_config, cfg, reader, claimed=False)}

    status = start_service(robot)
    if status["control_claimed"] or status["fault"]:
        raise RuntimeError(status["fault"] or "Service busy")
    check_motor_state(status)
    robot.startup_id = status["id"]
    with robot:
        print("[PiPER] Returning both arms to zero with open grippers", file=sys.stderr, flush=True)
        report = robot.home(approve_plan=lambda plan: plan.get("collision_checked") is True)
        for side in LAYOUT.arms:
            result = report["results"][side]
            if not result["reached"] or not result["gripper_open"]:
                raise RuntimeError(f"{side}: Home not confirmed")

    # Release the client lease only. The service keeps both CAN connections and holds zero.
    with Connection(path) as reader:
        final = reader.call("get_status")
        if (
            final["id"] != robot.startup_id
            or final["state"] != "HOLD"
            or final["fault"]
            or final["control_claimed"]
            or any(final["motors"][k] != "enabled" for k in LAYOUT.arms)
        ):
            raise RuntimeError("No confirmed two-arm hold after startup")
        state = reader.call("get_state")
        if any(state[k]["mode"] != [1, 1] or actuator_codes(state[k]["codes"]) != (64,) * 7 for k in LAYOUT.arms):
            raise RuntimeError("Lost enabled CAN/J feedback after Home")
    print("[PiPER] Home confirmed. Starting PEAR GUI", file=sys.stderr, flush=True)
    launch_gui()
