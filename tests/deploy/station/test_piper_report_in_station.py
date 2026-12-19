import csv
import json
import subprocess
import sys
from zipfile import ZipFile

from imageio_ffmpeg import count_frames_and_secs

from pear.deploy.station.records.recording.ffmpeg import FRAME_RATE, FFmpeg
from pear.deploy.station.records.task_files import TaskFiles
from recorded_task import RecordedTask
from repository import REPO


def test_export_camera_and_full_videos_skips_segments_without_turns(tmp_path, monkeypatch):
    # Use the station's bundled encoder for the standalone command.
    (tmp_path / "ffmpeg").symlink_to(FFmpeg.executable())
    monkeypatch.setenv("PATH", str(tmp_path), prepend=":")
    tasks = tmp_path / "tasks"
    task = {**RecordedTask.TASK, "instruction": "Hold </script>", "created": 1}
    records = RecordedTask.create(tasks / task["id"], task)
    for number in range(1, 4):
        start = 10 * number
        folder = records.add_segment(number, FRAME_RATE, started_monotonic_s=start)
        manifest = folder / TaskFiles.MANIFEST_NAME
        meta = json.loads(manifest.read_text())
        TaskFiles.write_json(manifest, dict(meta, started_wall_s=start, duration_s=1))
        if number == 2:
            continue
        if number == 3:
            (folder / "styled").mkdir()
            (folder / "head.mp4").rename(folder / "styled/full.mp4")
        attempt = TaskFiles.turn_id(number)
        records.start_turn(attempt, number, start + 0.1)
        records.append_event("action", start + 0.3, {"right_arm": {"x": 5}}, attempt)
        records.append_event("execution", start + 0.6, {"status": "completed"}, attempt)

    output = tmp_path / "review"
    script = REPO / "scripts/piper_report.py"
    subprocess.run([sys.executable, script, output, "--tasks", tasks], check=True)
    with ZipFile(output.with_suffix(".zip")) as archive:
        assert set(archive.namelist()) == {"index.html", "turns.csv", "01.mp4", "02.mp4"}
        assert b"Hold </script>" not in archive.read("index.html")
        rows = list(csv.DictReader(archive.read("turns.csv").decode("utf-8-sig").splitlines()))
    assert [(row["segment"], row["video"]) for row in rows] == [("001", "01.mp4"), ("003", "02.mp4")]
    for row in rows:
        assert row["right_dx"] == "5" and row["status"] == "completed"
        assert count_frames_and_secs(str(output / row["video"]))[0] == 15
