import json
from io import BytesIO
from pathlib import Path

import pytest
from PIL import Image
from playwright.sync_api import BrowserContext, Page, Route, WebSocketRoute, expect

from waiting import Waiting

LEASE_EXPIRY_WAIT_MS = 3300  # longer than the console's control lease: the tab of the test before no longer holds it
EXPECT_TIMEOUT_S = 5.0  # how long a poll looks for its value: as long as Playwright's assertions wait by default
POLL_S = 0.1  # between two looks of a poll

pytestmark = pytest.mark.usefixtures("station_login")


def test_camera_previews_and_enlargement_follow_frame_proportions(page: Page, context: BrowserContext) -> None:
    state = context.request.get("/api/state").json()
    sockets: list[WebSocketRoute] = []

    def serve_live(ws: WebSocketRoute) -> None:
        sockets.append(ws)
        ws.on_message(lambda _: ws.send(json.dumps({"type": "state", "data": state})))

    page.route_web_socket("**/api/live*", serve_live)
    page.goto("/")
    expect(page.get_by_text("Connected", exact=True)).to_be_visible()
    for index, size in enumerate([(640, 480), (640, 360), (360, 480)]):
        frame = BytesIO()
        Image.new("RGB", size).save(frame, format="JPEG")
        sockets[0].send(bytes([index]) + frame.getvalue())

    previews = page.locator(".camera-grid .camera-image img")
    expanded = page.locator(".camera.large .camera-image img")
    expect(previews).to_have_count(3)
    matches_frame = """imgs => imgs.every(img => {
        const box = img.parentElement.getBoundingClientRect();
        return box.width > 0 && Math.abs(box.width - box.height * img.naturalWidth / img.naturalHeight) < 1;
    })"""
    for width, height in [(1280, 800), (1920, 1080), (390, 844)]:
        page.set_viewport_size({"width": width, "height": height})
        Waiting.until(lambda: previews.evaluate_all(matches_frame), EXPECT_TIMEOUT_S, POLL_S)
        assert page.locator(".camera-grid .camera").evaluate_all("""cards => {
            const lower = document.querySelector('.lower-grid').getBoundingClientRect();
            return Math.abs(cards[0].getBoundingClientRect().left - lower.left) < 1 &&
                   Math.abs(cards.at(-1).getBoundingClientRect().right - lower.right) < 1;
        }""")
        page.get_by_role("button", name="Expand Overhead").click()
        expect(expanded).to_be_visible()
        Waiting.until(lambda: expanded.evaluate_all(matches_frame), EXPECT_TIMEOUT_S, POLL_S)
        expect(expanded).to_be_in_viewport(ratio=1)
        page.get_by_role("button", name="Close camera").click()


def test_one_failed_camera_leaves_healthy_previews_visible_and_gates_motor_enable(
    page: Page, context: BrowserContext, tmp_path: Path
) -> None:
    snapshot = context.request.get("/api/state").json()
    socket: WebSocketRoute | None = None
    state = {
        **snapshot,
        "owner": "",
        "robot": {"status": "OFF"},
        "task": None,
        "busy": False,
        "phase": "Disabled",
        "cameras": {
            "error": "top: Device disconnected",
            "errors": {"top": "Device disconnected"},
            "roles": {"left": {"age": 0.03}, "top": {"age": 99}, "right": {"age": 0.03}},
        },
    }

    def answer_claim(route: Route) -> None:
        state["owner"] = route.request.post_data_json["client_id"]
        route.fulfill(json={"claimed": True})

    def serve_live(ws: WebSocketRoute) -> None:
        nonlocal socket
        socket = ws
        ws.send(json.dumps({"type": "state", "data": state}))
        ws.on_message(lambda message: ws.send(json.dumps({"type": "state", "data": state})))

    page.route("**/api/control/claim", answer_claim)
    page.route_web_socket("**/api/live*", serve_live)
    commands: list[str] = []

    def record_command(route: Route) -> None:
        commands.append(route.request.post_data_json["command"])
        route.fulfill(json={"accepted": True})

    page.route("**/api/command", record_command)

    page.goto("/")
    expect(page.get_by_text("Connected", exact=True)).to_be_visible()
    cards = page.locator(".camera-grid .camera")
    expect(cards.nth(0).locator(".signal-overlay")).to_have_count(0)
    expect(cards.nth(1).locator(".signal-overlay")).to_have_text("Device disconnected")
    expect(cards.nth(2).locator(".signal-overlay")).to_have_count(0)
    expect(page.get_by_role("button", name="Enable Motors", exact=True)).to_be_disabled()

    reconnect = page.get_by_role("button", name="Reconnect cameras", exact=True)
    reconnect.click()
    assert commands == ["reconnect_cameras"]
    page.screenshot(path=tmp_path / "camera-partial-failure.png", full_page=True)

    state = {**state, "robot": {"status": "READY"}, "phase": "Holding"}
    socket.send(json.dumps({"type": "state", "data": state}))
    expect(reconnect).to_be_enabled()
    state = {**state, "phase": "Thinking", "busy": True}
    socket.send(json.dumps({"type": "state", "data": state}))
    expect(reconnect).to_be_disabled()


def test_explicit_camera_reconnect_completes_on_stand_in_hardware_and_leaves_motors_off(
    page: Page, context: BrowserContext
) -> None:
    page.wait_for_timeout(LEASE_EXPIRY_WAIT_MS)
    page.goto("/")
    reconnect = page.get_by_role("button", name="Reconnect cameras", exact=True)
    expect(reconnect).to_be_enabled()

    with page.expect_response(
        lambda r: r.url.endswith("/api/command") and r.request.post_data_json["command"] == "reconnect_cameras"
    ) as response:
        reconnect.click()
    assert response.value.ok

    def is_reconnected() -> bool:
        s = context.request.get("/api/state").json()
        return not s["busy"] and s["cameras"]["error"] is None

    Waiting.until(is_reconnected, EXPECT_TIMEOUT_S, POLL_S)
    expect(reconnect).to_be_enabled()
    # fresh cameras, which the page calls LIVE: the station tells it of no other mode
    expect(page.locator(".camera-grid .camera-live")).to_have_text(["LIVE", "LIVE", "LIVE"])

    state = context.request.get("/api/state").json()
    assert state["robot"]["status"] == "OFF"
    assert state["task"] is None
    assert state["cameras"]["error"] is None
