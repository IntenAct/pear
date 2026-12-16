"""The console must never infer the physical motor state from the local control session."""

import json

import pytest
from playwright.sync_api import expect

from pear.deploy.station.control.robot import ActionMode
from pear.deploy.station.control.robots.piper.robot import PiperRobot
from piper_rigs import simulated_station


@pytest.mark.usefixtures("station_login")
def test_release_displays_powered_motors_and_does_not_offer_an_owned_or_unavailable_service(page, context):
    state = context.request.get("/api/state").json()
    state.update(
        test_mode=True,
        backend="fake",
        owner="",
        profile=PiperRobot.profile(),
        phase="Disabled",
        cameras={"error": None, "roles": {side: {"age": 0} for side in ("left", "right", "top")}},
    )
    socket = None

    def publish():
        socket.send(json.dumps({"type": "state", "data": state}))

    def live(ws):
        nonlocal socket
        socket = ws
        publish()
        ws.on_message(lambda _: publish())

    def claim(route):
        state["owner"] = route.request.post_data_json["client_id"]
        route.fulfill(json={"owner": True})

    page.route("**/api/state", lambda route: route.fulfill(json=state))
    page.route("**/api/control/claim", claim)
    page.route_web_socket("**/api/live*", live)

    with simulated_station() as (settings, reader):
        robot = PiperRobot(settings, action_mode=ActionMode.JOINT)
        state["robot"] = robot.status(with_snapshot=True)
        page.goto("/")
        acquire = page.get_by_role("button", name="Acquire control and enable")
        card = page.locator(".status-card")
        expect(acquire).to_be_enabled()
        expect(card).to_contain_text("motors disabled")
        with robot:
            state.update(phase="Holding", robot=robot.status(with_snapshot=True))
            publish()
            page.get_by_role("button", name="Release control").click()
            expect(page.locator(".modal")).to_contain_text("may remain powered")
            expect(page.get_by_role("button", name="Disable Motors")).to_have_count(0)
            page.get_by_role("button", name="Close dialog", exact=True).click()
        state.update(phase="Disabled", robot=robot.status(with_snapshot=True))
        publish()
        expect(card).to_contain_text("Control released")
        expect(card).to_contain_text("motors enabled")
        expect(card).not_to_contain_text("motors disabled")
        assert not reader.call("get_status")["control_claimed"]
        state["robot"]["hardware"]["control_claimed"] = True
        publish()
        expect(card).to_contain_text("Another client has control")
        expect(acquire).to_be_disabled()
        hardware = state["robot"]["hardware"]
        hardware.update(control_claimed=False, config_mismatch=True)
        publish()
        expect(card).to_contain_text("configuration mismatch")
        expect(card).to_contain_text("motors enabled")
        expect(acquire).to_be_disabled()
        hardware.update(config_mismatch=False, fault="Original hardware fault")
        state["robot"].update(status="FAULT")
        state.update(phase="Recovering control")
        publish()
        expect(card).to_contain_text("Recovering the hold")
        state.update(phase="Fault", error="Control recovery failed: unstable")
        publish()
        expect(card).to_contain_text("Control recovery failed: unstable")
        state["robot"].update(session_closed=True)
        publish()
        expect(card).to_contain_text("Release control")
        expect(page.get_by_role("button", name="Recover control")).to_have_count(0)
        expect(page.get_by_role("button", name="Release control")).to_be_enabled()
        state.update(phase="Disabled", robot=robot.status(with_snapshot=True))
        state["robot"]["hardware"] = None
        publish()
        expect(acquire).to_be_disabled()
        expect(card).to_contain_text("Motor state unknown")


@pytest.mark.usefixtures("station_login")
def test_piper_ik_view_uses_measured_pose_and_latest_action(page, context):
    from pear.deploy.station.control.robots.piper.motion.actions import CartesianDelta

    state = context.request.get("/api/state").json()
    state.update(
        profile=PiperRobot.profile(),
        task={"id": "demo", "instruction": "Lift", "created": 0, "model": "demo", "model_label": "Demo"},
        phase="Holding",
        test_mode=True,
        backend="fake",
    )
    with simulated_station() as (settings, _), PiperRobot(settings) as robot:
        state["robot"] = robot.status(with_snapshot=True)
        lift = CartesianDelta(side="left", delta_position_cm=[0, 0, 5], delta_rpy_rad=[0, 0, 0])
        assert robot.execute(lift).status == "completed"
        solved = robot.last_ik
        assert robot.execute(lift.model_copy(update={"delta_position_cm": [0, 0, -50]})).status == "rejected"
        rejected = robot.last_ik

    socket = None

    def live(ws):
        nonlocal socket
        socket = ws
        ws.send(json.dumps({"type": "state", "data": state}))
        ws.on_message(lambda _: ws.send(json.dumps({"type": "state", "data": state})))

    def send(number, kind, **data):
        payload = {"attempt": str(number), "turn_number": number, **data}
        socket.send(json.dumps({"id": number, "type": kind, "task_id": "demo", "data": payload}))

    page.route("**/api/state", lambda route: route.fulfill(json=state))
    page.route("**/api/control/claim", lambda route: route.fulfill(json={"owner": True}))
    page.route_web_socket("**/api/live*", live)
    model_requests = []
    page.on("request", lambda req: model_requests.append(req.url) if "piper.glb" in req.url else None)
    page.goto("/")
    panel = page.get_by_role("region", name="Piper inverse kinematics")
    expect(panel.locator("canvas")).to_be_visible()
    expect(panel).to_contain_text("19.8 / 30.0 / 22.6")
    send(1, "phase", phase="Executing", ik=solved)
    expect(panel).to_contain_text("Turn 1 · IK solved")
    expect(panel).to_contain_text("50.0 mm · 0.0°")
    assert panel.evaluate("el => el.scrollHeight <= el.clientHeight")
    for label in ("Top", "Front", "Reset", "Expand IK view", "Shrink IK view"):
        panel.get_by_role("button", name=label, exact=True).click()
    send(2, "execution", status="rejected", ik=rejected)
    send(3, "turn_started", phase="Thinking")
    expect(panel).to_contain_text("Turn 2 · IK rejected")
    expect(panel).to_contain_text("Pose below the commissioned floor")
    state["phase"] = "Paused"
    socket.send(json.dumps({"type": "state", "data": state}))
    expect(panel).to_contain_text("Turn 2 · IK rejected")
    send(4, "action", type="gripper")
    expect(panel).to_contain_text("Live joints")
    expect(panel).not_to_contain_text("50.0 mm")
    panel.get_by_role("button", name="Inverse kinematics").click()
    expect(panel.locator("canvas")).to_have_count(0)
    socket.close()
    expect(panel).to_contain_text("Disconnected")
    expect(panel).to_contain_text("Live joints")
    panel.get_by_role("button", name="Inverse kinematics").click()
    expect(panel.locator("canvas")).to_be_visible()
    expect(panel).not_to_contain_text("IK rejected")
    assert len(model_requests) == 1  # all arms, targets and reopened views share the same model

    # With IK open, the page scrolls past the scene and the thread scrolls independently.
    page.set_viewport_size({"width": 1280, "height": 800})
    for number in range(5, 25):
        send(number, "model_output", answer=f"Step {number}")
    thread = page.locator(".conversation-scroll")
    expect(thread.locator('[data-turn-number="24"]')).to_be_visible()
    assert thread.evaluate("el => el.clientHeight") >= 320
    panel.get_by_role("button", name="Expand IK view").click()
    assert thread.evaluate("el => el.clientHeight") >= 320
    for width in (1280, 1920):
        page.set_viewport_size({"width": width, "height": 800})
        page.evaluate("window.scrollTo(0, 0)")
        panel.locator("canvas").hover()
        y = page.evaluate("window.scrollY")
        page.mouse.wheel(0, 1400)
        page.wait_for_function("y => window.scrollY > y", arg=y)
        assert page.locator("main").evaluate("el => el.scrollTop") == 0
        expect(page.locator(".topbar")).to_be_in_viewport()
        expect(page.locator(".composer")).to_be_in_viewport()
    thread.hover()
    before = thread.evaluate("el => el.scrollTop")
    page.mouse.wheel(0, -300)
    page.wait_for_function("y => document.querySelector('.conversation-scroll').scrollTop < y", arg=before)
    expect(page.get_by_role("button", name="Latest", exact=True)).to_be_visible()
