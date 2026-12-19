"""Export saved PiPER recordings as a portable replay page, CSV and compact MP4s.

Run from the repository root with Python 3 and ffmpeg (libx264) on PATH:
    python3 scripts/piper_report.py runs/piper-review
Open index.html locally or unzip the sibling .zip on another device.
"""

import argparse
import base64
import csv
import json
import subprocess
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

CAMERAS = ("head", "left_wrist", "right_wrist")


def compress(source: Path, target: Path) -> None:
    if source.is_dir():
        # Compact recordings store the camera streams only. Compose directly into the requested export.
        inputs = []
        for camera in CAMERAS:
            inputs.extend(["-threads", "2", "-i", str(source / f"{camera}.mp4")])
        filters = [
            "-filter_complex",
            "[0:v]fps=15[head];[1:v]fps=15,scale=320:240[left];[2:v]fps=15,scale=320:240[right];"
            "[left][right]vstack[wrists];[head][wrists]hstack",
        ]
    else:
        inputs = ["-threads", "4", "-i", str(source)]
        filters = ["-vf", "fps=15,scale=1280:720:flags=lanczos"]
    subprocess.run(
        [
            "ffmpeg",
            "-nostdin",
            "-v",
            "error",
            "-xerror",
            "-n",
            *inputs,
            "-an",
            *filters,
            "-c:v",
            "libx264",
            "-preset",
            "veryfast",
            "-threads",
            "6",
            "-g",
            "120",
            "-crf",
            "27",
            "-pix_fmt",
            "yuv420p",
            "-movflags",
            "+faststart",
            str(target),
        ],
        check=True,
    )
    print(f"{target.name}   {target.stat().st_size / 1e6:.1f} MB", flush=True)


def encode_videos(sources: list[Path], output: Path) -> None:
    with ThreadPoolExecutor(max_workers=2) as pool:
        list(pool.map(compress, sources, [output / f"{i:02}.mp4" for i in range(1, len(sources) + 1)]))


def rejection(message: str) -> str:
    if "Insufficient clearance" in message:
        if "site.table" in message:
            return "与桌面间距不足"
        if "left." in message and "right." in message:
            return "双臂间距不足"
        return "间距不足"
    if "J5 upper limit" in message:
        return "逆解受 J5 上限约束"
    return "其他拒绝"


def read_clip(task: Path, meta: dict) -> dict | None:
    """Collect the turns that started while this segment was recording."""
    info = json.loads((task / "task.json").read_text())
    turns = {}
    with (task / "events.jsonl").open() as events:
        for line in events:
            event = json.loads(line)
            elapsed = round(event["monotonic_s"] - meta["started_monotonic_s"], 3)
            if not 0 <= elapsed <= meta["duration_s"]:
                continue
            kind, data = event["type"], event["data"]
            attempt = data.get("attempt")
            if kind == "turn_started":
                turns[attempt] = dict(number=data["turn_number"], start_s=elapsed, status="unfinished")
            if attempt not in turns:
                continue
            turn = turns[attempt]
            if kind == "action":
                turn["action_s"] = elapsed
                for side in ("left", "right"):
                    for axis, value in data.get(side + "_arm", {}).items():
                        turn[f"{side}_d{axis}"] = value
                    turn[side + "_grip_command"] = data.get(side + "_gripper", {}).get("width")
            elif kind == "execution":
                turn.update(end_s=elapsed, status=data["status"])
                turn["message"] = (data.get("error") or {}).get("message", "")
                if data["status"] == "rejected":
                    turn["cause"] = rejection(turn["message"])
                state = data.get("measured_state") or {}
                for side in ("left", "right"):
                    for axis, value in state.get(side + "_arm", {}).items():
                        turn[f"{side}_{axis}"] = value
                    turn[side + "_width"] = state.get(side + "_gripper", {}).get("width")
                    turn[side + "_outcome"] = (data.get("gripper_outcomes") or {}).get(side)
    if not turns:
        return None
    head = task / "turns" / f"{next(iter(turns.values()))['number']:03}-head.jpg"
    return dict(
        thumbnail=base64.b64encode(head.read_bytes()).decode() if head.is_file() else "",
        task=info["id"],
        segment=meta["id"],
        instruction=info["instruction"],
        date=datetime.fromtimestamp(meta["started_wall_s"]).strftime("%Y-%m-%d %H:%M:%S"),
        duration=meta["duration_s"],
        reason=meta.get("reason") or "",
        turns=list(turns.values()),
    )


def write_report(clips: list[dict], output: Path) -> None:
    rows = []
    for i, clip in enumerate(clips, 1):
        clip["video"] = f"{i:02}.mp4"
        for turn in clip["turns"]:
            rows.append(dict(video=clip["video"], task=clip["task"], segment=clip["segment"], **turn))
    table = output / "turns.csv"
    with table.open("w", encoding="utf-8-sig", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=list(dict.fromkeys(key for row in rows for key in row)))
        writer.writeheader()
        writer.writerows(rows)
    template = Path(__file__).with_suffix(".html").read_text()
    page = output / "index.html"
    data = json.dumps(clips, ensure_ascii=False, allow_nan=False, separators=(",", ":")).replace("<", r"\u003c")
    page.write_text(template.replace("__CLIPS__", data))
    archive = output.with_name(output.name + ".zip")
    with ZipFile(archive, "x", compression=ZIP_DEFLATED) as bundle:
        for path in [page, table, *(output / clip["video"] for clip in clips)]:
            bundle.write(path, path.name)
    print(f"{page}   {archive}   {archive.stat().st_size / 1e6:.1f} MB")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="New output directory")
    parser.add_argument("--tasks", type=Path, default=Path(".station/runs/piper/tasks"))
    args = parser.parse_args()
    if args.output.with_name(args.output.name + ".zip").exists():
        parser.error("Archive already exists. Choose a new output directory.")
    recordings = []
    for manifest in args.tasks.glob("*/recordings/*/recording.json"):
        video = manifest.parent / "styled/full.mp4"
        meta = json.loads(manifest.read_text())
        if meta["status"] != "saved":
            print(f"Skipping unsaved recording: {manifest}")
            continue
        if not video.is_file():
            video = manifest.parent
            if not all((video / f"{name}.mp4").is_file() for name in CAMERAS):
                print(f"Skipping recording with missing camera videos: {manifest}")
                continue
        clip = read_clip(manifest.parents[2], meta)
        if clip is None:
            print(f"Skipping recording without turns: {manifest}")
            continue
        clip["camera_layout"] = video.is_dir()
        recordings.append((clip, video))
    if not recordings:
        parser.error(f"No recordings with video and turns found in {args.tasks}")
    recordings.sort(key=lambda pair: pair[0]["date"])
    args.output.mkdir(parents=True)
    encode_videos([video for _, video in recordings], args.output)
    write_report([clip for clip, _ in recordings], args.output)


if __name__ == "__main__":
    main()
