"""PiPER task protocol v1. Each model can deploy this transport independently."""

import argparse
import asyncio
import multiprocessing as mp
import os
import signal
import socket
import sys
import threading
import traceback
from contextlib import asynccontextmanager, suppress

import msgpack
from aiohttp import WSMsgType, web


class UnreachableCallError(ValueError):
    """AIO rejected a planned move due to collision or workspace bounds."""


def pack(data):
    return msgpack.packb(data, use_bin_type=True, default=lambda a: a.tolist())


class StationLink:
    """Synchronous device calls from a model worker. No Python objects cross the network."""

    def __init__(self, pipe, request, cancelled, pause_requested):
        self.pipe = pipe
        self.task = request["task"]
        self.site = request["site"]
        self.instruction = request["instruction"]
        self.options = request["options"]
        self.number = 0
        self.lock = threading.Lock()
        self.request_lock = threading.Lock()
        self.cancelled = cancelled
        self.pause_requested = pause_requested

    def send(self, kind, **fields):
        with self.lock:
            self.pipe.send_bytes(pack(dict(type=kind, task=self.task, **fields)))

    def event(self, text, *, section=""):
        if not self.cancelled.is_set():
            text = str(text)
            if len(text) > 65536:
                text = text[:32768] + "\n… [truncated] …\n" + text[-32768:]
            self.send("event", text=text, section=section)

    def checkpoint(self):
        """Pause only at a model-defined boundary. Never retain an unexecuted command."""
        if self.pause_requested.is_set():
            self.send("paused")
            while self.pause_requested.is_set():
                if self.cancelled.wait(0.05):
                    raise InterruptedError("Operator stopped the task")
            self.send("resumed")

    def call(self, op, **args):
        with self.request_lock:
            return self._call(op, args)

    def _call(self, op, args):
        if self.cancelled.is_set():
            raise InterruptedError("Operator stopped the task")
        self.number += 1
        self.send("call", id=self.number, op=op, args=args)
        while not self.pipe.poll(0.05):
            if self.cancelled.is_set():
                raise InterruptedError("Operator stopped the task")
        result = msgpack.unpackb(self.pipe.recv_bytes(), raw=False)
        if result.get("id") != self.number or result["task"] != self.task:
            raise RuntimeError("Out-of-order AIO reply")
        if result.get("error"):
            err_type = result.get("error_type")
            if err_type == "unreachable":
                raise UnreachableCallError(result["error"])
            error = ValueError if err_type == "value" else RuntimeError
            raise error(result["error"])
        return result["data"]


def _run(pipe, request, run, config, cancelled, pause_requested):
    link = StationLink(pipe, request, cancelled, pause_requested)
    try:
        run(link, config)
    except BaseException as exc:
        if cancelled.is_set():
            return
        traceback.print_exc()
        with suppress(OSError):
            link.send("end", error=str(exc) or type(exc).__name__)
    else:
        link.send("end", error="")
    finally:
        pipe.close()


async def relay(ws, request, run, config, incoming, *, can_pause, stop_by_signal):
    ctx = mp.get_context("spawn")
    pipe, child = ctx.Pipe()
    cancelled, pause_requested = ctx.Event(), ctx.Event()
    worker = ctx.Process(target=_run, args=(child, request, run, config, cancelled, pause_requested))
    worker.start()
    child.close()
    task = request["task"]
    outstanding = None

    async def publish():
        nonlocal outstanding
        try:
            while True:
                payload = await asyncio.to_thread(pipe.recv_bytes)
                message = msgpack.unpackb(payload, raw=False)
                if message["type"] == "call":
                    outstanding = message["id"]
                if message["type"] == "end":
                    return message
                await ws.send_bytes(payload)
        except EOFError:
            return dict(type="end", task=task, error="Model worker exited")

    async def receive():
        nonlocal outstanding
        while (payload := await incoming.get()) is not None:
            message = msgpack.unpackb(payload, raw=False)
            if message["task"] != task:
                raise ValueError("Expired task")
            if message["type"] == "stop":
                return dict(type="end", task=task, error="Stopped")
            if can_pause and message["type"] in ("pause", "resume"):
                if message["type"] == "pause":
                    pause_requested.set()
                else:
                    pause_requested.clear()
                continue
            if message["type"] != "result" or outstanding is None or message["id"] != outstanding:
                raise ValueError("Unexpected AIO reply")
            outstanding = None
            await asyncio.to_thread(pipe.send_bytes, payload)

    sender, receiver = asyncio.create_task(publish()), asyncio.create_task(receive())
    try:
        done, _ = await asyncio.wait([sender, receiver], return_when=asyncio.FIRST_COMPLETED)
        result = receiver.result() if receiver in done else sender.result()
    finally:
        receiver.cancel()
        sender.cancel()
        await asyncio.gather(sender, receiver, return_exceptions=True)
        if worker.is_alive():
            # Unblock outstanding device calls and give native task cleanup a chance
            # to save the interrupted turn. Some workers handle SIGTERM directly.
            cancelled.set()
            if not stop_by_signal:
                await asyncio.to_thread(worker.join, 0.5)
            if worker.is_alive():
                worker.terminate()
        await asyncio.to_thread(worker.join, 3)
        if worker.is_alive():
            worker.kill()
            await asyncio.to_thread(worker.join)
        pipe.close()
        worker.close()
    if result and not ws.closed:
        await ws.send_bytes(pack(result))


def application(model, run, config, defaults, *, can_pause=False, stop_by_signal=False):
    active = False
    app = web.Application()

    async def health(request):
        return web.json_response(dict(model=model, protocol=1, busy=active))

    async def connect(request):
        nonlocal active
        if "Origin" in request.headers:
            raise web.HTTPForbidden()
        ws = web.WebSocketResponse(heartbeat=3, max_msg_size=16 << 20, compress=False)
        await ws.prepare(request)
        await ws.send_bytes(pack(dict(type="hello", protocol=1, model=model, defaults=defaults, can_pause=can_pause)))
        running = None
        incoming = asyncio.Queue(maxsize=16)

        async def task(request):
            nonlocal active
            try:
                await relay(ws, request, run, config, incoming, can_pause=can_pause, stop_by_signal=stop_by_signal)
            except (ValueError, TypeError, KeyError, OSError):
                await ws.close(code=1002)
            finally:
                active = False

        # This coroutine must keep reading ping frames even while joining a model process.
        try:
            async for frame in ws:
                if frame.type != WSMsgType.BINARY:
                    break
                if running and not running.done():
                    incoming.put_nowait(frame.data)
                    continue
                msg = msgpack.unpackb(frame.data, raw=False)
                if (
                    msg["type"] != "start"
                    or msg["model"] != model
                    or not isinstance(msg["task"], str)
                    or not isinstance(msg["instruction"], str)
                    or not msg["instruction"].strip()
                    or not isinstance(msg["options"], dict)
                    or not isinstance(msg["site"], dict)
                ):
                    raise ValueError("Expected a task start")
                if active:
                    await ws.send_bytes(pack(dict(type="end", task=msg["task"], error="Model busy")))
                    continue
                active = True
                incoming = asyncio.Queue(maxsize=16)
                running = asyncio.create_task(task(msg))
        except (ValueError, TypeError, KeyError, OSError, asyncio.QueueFull):
            await ws.close(code=1002)
        finally:
            if running:
                with suppress(asyncio.QueueFull):
                    incoming.put_nowait(None)
                await asyncio.shield(running)
        return ws

    app.router.add_get("/health", health)
    app.router.add_get("/piper", connect)
    return app


def parser(name, port):
    cli = argparse.ArgumentParser(
        prog="./start-piper",
        description=f"{name} PiPER task server (no devices)",
        epilog="Use Models in the AIO console to launch and control tasks.",
    )
    cli.add_argument("--host", default="127.0.0.1", help="bind address for the AIO connection")
    cli.add_argument("--port", type=int, default=port)
    cli.add_argument("--managed", action="store_true", help="AIO only: stop on stdin close, report readiness")
    return cli


CHILDREN = web.AppKey("managed inference processes", list)


@asynccontextmanager
async def inference_process(app, *args, env=None):
    proc = await asyncio.create_subprocess_exec(
        *args, env=env, stdin=asyncio.subprocess.DEVNULL, stdout=sys.stderr, start_new_session=True
    )
    if CHILDREN in app:
        app[CHILDREN].append(proc)
    try:
        yield proc
    finally:
        if proc.returncode is None:
            with suppress(ProcessLookupError):
                os.killpg(proc.pid, signal.SIGTERM)
            try:
                await asyncio.wait_for(proc.wait(), 15)
            except TimeoutError:
                with suppress(ProcessLookupError):
                    os.killpg(proc.pid, signal.SIGKILL)
                await proc.wait()


async def managed(app, port):
    """The AIO process owns stdin for the lifetime of this server."""
    loop = asyncio.get_running_loop()
    owner = asyncio.current_task()
    app[CHILDREN] = []
    runner = web.AppRunner(app, access_log=None, shutdown_timeout=5, handler_cancellation=True)

    def stop():
        loop.remove_reader(0)
        if not owner.cancelling():
            owner.cancel()

    loop.add_reader(0, stop)
    loop.add_signal_handler(signal.SIGTERM, stop)
    loop.add_signal_handler(signal.SIGHUP, stop)
    sock = None
    try:
        # Reserve before loading weights. An occupied port must never attach
        # the console to a different task service, even if its model ID matches.
        sock = socket.create_server(("127.0.0.1", port))
        await runner.setup()
        await web.SockSite(runner, sock).start()
        print("PIPER_READY", sock.getsockname()[1], flush=True)
        while all(proc.returncode is None for proc in app[CHILDREN]):
            await asyncio.sleep(0.5)
        raise RuntimeError("Inference process exited")
    except asyncio.CancelledError:
        pass
    finally:
        loop.remove_reader(0)
        await runner.cleanup()
        loop.remove_signal_handler(signal.SIGTERM)
        loop.remove_signal_handler(signal.SIGHUP)
        if sock is not None:
            sock.close()


def serve(app, args):
    if args.managed:
        asyncio.run(managed(app, args.port))
    else:
        web.run_app(app, host=args.host, port=args.port, access_log=None, shutdown_timeout=5, handler_cancellation=True)
