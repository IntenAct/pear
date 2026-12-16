"""Supervised per-camera capture with the same final pixels in preview, snapshot and model input."""

import time
from dataclasses import replace

import numpy as np

from pear.deploy.station.control.cameras import CameraSource
from pear.deploy.station.control.robots.piper.config import CameraConfig
from pear.deploy.station.control.robots.yam.hardware.cameras import CaptureWorker as RealSenseWorker
from pear.deploy.station.control.robots.yam.hardware.cameras import LiveCameras as SupervisedCameras
from pear.deploy.station.control.robots.yam.hardware.cameras import RealSenseCameras


class CaptureWorker(RealSenseWorker):
    @staticmethod
    def main(camera, *args):
        worker = CaptureWorker(camera.serial, *args)
        worker.camera = camera
        worker.run()

    def start_color_stream(self):
        import pyrealsense2 as rs

        pipeline, config = rs.pipeline(), rs.config()
        config.enable_device(self.serial)
        config.enable_stream(rs.stream.color, 640, 480, rs.format.rgb8, self.camera.fps)
        profile = pipeline.start(config)
        try:
            sensor = profile.get_device().first_color_sensor()
            if self.camera.exposure is not None:
                sensor.set_option(rs.option.enable_auto_exposure, 0.0)
                sensor.set_option(rs.option.exposure, self.camera.exposure)
                if self.camera.gain is not None:
                    sensor.set_option(rs.option.gain, self.camera.gain)
            elif sensor.supports(rs.option.enable_auto_exposure):
                sensor.set_option(rs.option.enable_auto_exposure, 1.0)
            return pipeline, profile
        except BaseException:
            pipeline.stop()
            raise


def transform(rgb: np.ndarray, camera: CameraConfig) -> np.ndarray:
    rgb = np.rot90(rgb, -camera.rotate_deg // 90)
    if c := camera.crop:
        rgb = rgb[c.y_offset : c.y_offset + c.height, c.x_offset : c.x_offset + c.width]
    return np.ascontiguousarray(rgb)


class LiveCameras(SupervisedCameras):
    MAX_SKEW_S = 0.1

    def __init__(self, robot_config):
        self.configs = {c.role: c for c in robot_config.cameras}
        # The supervisor normally crops raw frames. Here crop coordinates follow rotation.
        super().__init__(replace(robot_config, cameras=[replace(c, crop=None) for c in robot_config.cameras]))

    @staticmethod
    def capture_target(camera):
        return CaptureWorker.main, camera

    def read_preview(self):
        frames, errors = super().read_preview()
        for role, frame in frames.items():
            frame["rgb"] = transform(frame["rgb"], self.configs[role])
        return frames, errors

    def read(self):
        frames = super().read()
        times = [f["received_monotonic_s"] for f in frames.values()]
        if (
            len(times) != 3
            or max(times) - min(times) > self.MAX_SKEW_S
            or time.monotonic() - min(times) > self.MAX_AGE_S
        ):
            raise RuntimeError("Incomplete, stale or unsynchronized camera frames")
        return frames


__all__ = ["CaptureWorker", "LiveCameras", "RealSenseCameras", "transform"]


class SimulatedCameras(CameraSource):
    """Visibly artificial frames for exercising the UI with the isolated simulator."""

    def __init__(self, config):
        from PIL import Image, ImageDraw

        self.images = {}
        for camera in config.cameras:
            image = Image.new("RGB", (640, 480), "#25374b")
            ImageDraw.Draw(image).text((32, 32), f"SIMULATION / {camera.role}", font_size=32)
            self.images[camera.role] = transform(np.asarray(image), camera)
        self.closed = False

    def read_preview(self):
        if self.closed:
            return {}, {role: "Closed" for role in self.images}
        now = time.monotonic()
        return {
            role: {"rgb": image.copy(), "received_monotonic_s": now, "frame_number": int(now * 30)}
            for role, image in self.images.items()
        }, {}

    def read(self):
        frames, errors = self.read_preview()
        if errors:
            raise RuntimeError("Simulation cameras closed")
        return frames

    def close(self):
        self.closed = True
