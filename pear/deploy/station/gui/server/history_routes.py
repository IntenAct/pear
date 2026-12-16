import asyncio
import json
import re
import tempfile
from pathlib import Path
from typing import Any

from aiohttp import web

from pear.deploy.station.gui.console.console import Console
from pear.deploy.station.gui.console.task_run import RECORD_URL, TURN_IMAGE_URL
from pear.deploy.station.records.annotations import Annotations
from pear.deploy.station.records.task_events import TaskEvents
from pear.deploy.station.records.task_files import TaskFiles


class TaskRoutes:
    """The base of the routes about past tasks: the console, and the folder of the task a route names."""

    def __init__(self, console: Console) -> None:
        self.console = console

    def task_files(self, request: web.Request) -> TaskFiles:
        """Returns the folder of the task the route names; an id of no task is not found."""
        files = TaskFiles.find(self.console.root, request.match_info["task_id"])
        if files is None:
            raise web.HTTPNotFound()

        return files


class HistoryRoutes(TaskRoutes):
    """The list of the tasks, their tags, and the events, recordings and records of a past task."""

    RECORD_NAME_PATTERN = re.compile(r"[a-zA-Z0-9_.-]+")  # the name of a file of a task's folder that may be served

    def add_routes(self, router: web.UrlDispatcher) -> None:
        """Adds the routes to ``router``."""
        router.add_get("/api/history", self.history)
        router.add_delete("/api/history/{task_id}", self.delete_task)
        router.add_get("/api/tags", self.tags)
        router.add_get("/api/history/{task_id}/annotations", self.task_annotations)
        router.add_post("/api/history/{task_id}/annotations", self.update_annotations)
        router.add_get("/api/history/{task_id}/events", self.events)
        router.add_get("/api/history/{task_id}/recordings", self.recordings)
        router.add_get("/api/history/{task_id}/recordings/merged", self.merged_recordings)
        router.add_post("/api/history/{task_id}/recordings/merged", self.render_merged_recordings)
        router.add_post("/api/history/{task_id}/recordings/{segment}/styled", self.styled_recording)
        router.add_get(RECORD_URL, self.record)
        router.add_get(TURN_IMAGE_URL, self.turn_image)

    async def history(self, request: web.Request) -> web.Response:
        """Answers every task's record with its tags, the latest first."""
        return web.json_response(await asyncio.to_thread(self.all_tasks))

    async def delete_task(self, request: web.Request) -> web.Response:
        """Deletes one saved task and its media once the station has finished writing them."""
        files = self.task_files(request)
        await asyncio.to_thread(self._delete_task, files)
        return web.json_response({"deleted": True})

    def _delete_task(self, files: TaskFiles) -> None:
        task_id = files.directory.name
        recordings = self.console.recordings
        # Move the folder out of history atomically. Remove the potentially large videos outside the locks.
        with tempfile.TemporaryDirectory(dir=self.console.root) as temporary:
            with recordings.render_lock, Annotations.write_lock:
                if files.directory.is_symlink() or not files.task_path.is_file():
                    raise web.HTTPNotFound()
                if (self.console.task_run.task or {}).get("id") == task_id:
                    raise ValueError("End the current task in Workspace before deleting it.")
                if any(
                    s.manifest["task_id"] == task_id and s.thread.is_alive() for s in recordings.live_segments
                ) or any(key[0] == task_id and job.thread.is_alive() for key, job in recordings.render_jobs.items()):
                    raise ValueError("Recordings are still processing. Try again when they finish.")
                files.directory.rename(Path(temporary) / task_id)

    async def tags(self, request: web.Request) -> web.Response:
        """Answers how many tasks carry each tag."""
        tasks = await asyncio.to_thread(self.all_tasks)
        return web.json_response(Annotations.tag_counts(tasks))

    async def task_annotations(self, request: web.Request) -> web.Response:
        """Answers a task's tags."""
        files = self.task_files(request)
        return web.json_response(await asyncio.to_thread(Annotations.read, files))

    async def update_annotations(self, request: web.Request) -> web.Response:
        """Replaces a task's tags, and answers them as they are kept."""
        files = self.task_files(request)
        body = await request.json()
        if not isinstance(body, dict) or body.keys() != {"tags"}:
            raise ValueError("Send tags")

        # tags are records, not robot commands: any authenticated tab may edit them
        annotations = await asyncio.to_thread(self.console.annotations.update, files, tags=body["tags"])
        return web.json_response(annotations)

    async def events(self, request: web.Request) -> web.Response:
        """Answers the events of a task that the page shows."""
        files = self.task_files(request)
        if not files.events_path.exists():
            return web.json_response([])

        return web.json_response(await asyncio.to_thread(TaskEvents(files.events_path).read_shown))

    async def recordings(self, request: web.Request) -> web.Response:
        """Answers the manifests of a task's recording segments."""
        files = self.task_files(request)
        segments = await asyncio.to_thread(self.console.recordings.segments, files.directory.name)

        return web.json_response(segments)

    async def merged_recordings(self, request: web.Request) -> web.Response:
        """Answers the state of a task's joined videos."""
        files = self.task_files(request)
        return web.json_response(await asyncio.to_thread(self.console.recordings.merged_status, files.directory.name))

    async def render_merged_recordings(self, request: web.Request) -> web.Response:
        """Starts the render of a task's joined videos, and answers their state."""
        # joining the files is a records operation, not a robot command: any authenticated tab
        files = self.task_files(request)
        merged_status = await asyncio.to_thread(
            self.console.recordings.request_render, files.directory.name, TaskFiles.MERGED_FOLDER
        )

        return web.json_response(merged_status)

    async def styled_recording(self, request: web.Request) -> web.Response:
        """Starts the render of one segment's styled videos again, and answers their state."""
        files = self.task_files(request)
        segment_id = request.match_info["segment"]
        if not segment_id.isdigit():
            raise web.HTTPNotFound()

        styled_status = await asyncio.to_thread(
            self.console.recordings.request_render, files.directory.name, segment_id
        )
        return web.json_response(styled_status)

    async def record(self, request: web.Request) -> web.FileResponse:
        """Answers one file of a task's folder."""
        return self._send_file(self.task_files(request).directory, request.match_info["name"])

    async def turn_image(self, request: web.Request) -> web.FileResponse:
        """Answers a camera frame one of a task's turns showed the model."""
        return self._send_file(self.task_files(request).turns_directory, request.match_info["name"])

    def all_tasks(self) -> list[dict[str, Any]]:
        """Returns every task's record with its tags, the latest first."""
        # every task is listed: tag filters must reach the oldest evaluations too
        tasks = []
        for path in self.console.root.glob(f"*/{TaskFiles.TASK_NAME}"):
            try:
                modified = path.stat().st_mtime
                task = json.loads(path.read_text())
            except FileNotFoundError:
                continue  # another tab deleted it while the list was loading
            tasks.append((modified, {**task, **Annotations.read(TaskFiles(path.parent))}))
        return [task for _, task in sorted(tasks, key=lambda item: item[0], reverse=True)]

    def _send_file(self, folder: Path, name: str) -> web.FileResponse:
        """Answers the file ``name`` of ``folder``; a name that is not a plain file's is not found."""
        path = folder / name
        if not self.RECORD_NAME_PATTERN.fullmatch(name) or name.startswith(".") or not path.is_file():
            raise web.HTTPNotFound()

        return web.FileResponse(path)
