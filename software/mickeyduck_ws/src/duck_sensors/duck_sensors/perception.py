"""Slow devices run independently of the motor control thread."""

import glob
import math
import subprocess
import threading
from pathlib import Path

import cv2
import numpy as np
from sensor_msgs.msg import CameraInfo, CompressedImage, Range


class Perception:
    def __init__(self, node, camera, fake):
        self.node, self.camera, self.fake = node, camera, fake
        self.done = threading.Event()
        self.image = node.create_publisher(CompressedImage, "/camera/image/compressed", 1)
        self.info = node.create_publisher(CameraInfo, "/camera/camera_info", 1)
        self.range = node.create_publisher(Range, "/tof/range", 1)
        self.threads = []
        for device, run in (("camera", self.camera_loop), ("tof", self.tof_loop)):
            thread = threading.Thread(target=self.worker, args=(device, run), daemon=True)
            self.threads.append(thread)
            thread.start()

    def worker(self, name, run):
        while not self.done.is_set():
            try:
                run()
            except Exception as exc:
                self.node.get_logger().warning(f"{name}: {exc}", throttle_duration_sec=5.0)
                self.done.wait(1.)

    def camera_loop(self):
        c = self.camera
        w, h = c["width"], c["height"]
        k = c["camera_matrix"]
        info = CameraInfo(width=w, height=h, k=k, distortion_model=c["distortion_model"],
                          d=c["distortion_coefficients"], r=np.eye(3).flatten().tolist(),
                          p=[k[0],0.,k[2],0.,0.,k[4],k[5],0.,0.,0.,1.,0.])
        info.header.frame_id = "camera_upright_optical"
        cap = None
        try:
            if self.fake:
                frame = np.zeros((h, w, 3), dtype=np.uint8)
                cv2.putText(frame, "FAKE CAMERA", (12, 35), cv2.FONT_HERSHEY_SIMPLEX, 1, (255,255,255), 2)
            else:
                devices = sorted(glob.glob(c["device_glob"]))
                if not devices:
                    raise OSError("camera index0 unavailable")
                path = str(Path(devices[0]).resolve())
                cap = cv2.VideoCapture(path, cv2.CAP_V4L2)
                if not cap.isOpened():
                    raise OSError(f"cannot open {path}")
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*c["pixel_format"]))
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
                subprocess.run(["v4l2-ctl", "-d", path, "-c", "power_line_frequency=2"],
                               check=True, timeout=2, capture_output=True)
            while not self.done.is_set():
                if cap is not None:
                    ok, frame = cap.read()
                    if not ok or frame.shape[:2] != (h, w):
                        raise OSError("camera frame missing or wrong dimensions")
                    frame = cv2.rotate(frame, cv2.ROTATE_180)
                ok, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 75])
                if not ok:
                    raise OSError("JPEG encoding failed")
                info.header.stamp = self.node.get_clock().now().to_msg()
                self.image.publish(CompressedImage(header=info.header, format="jpeg", data=jpeg.tobytes()))
                self.info.publish(info)
                self.node.seen("camera")
                self.done.wait(0.1)
        finally:
            if cap is not None:
                cap.release()

    def tof_loop(self):
        i2c = None
        try:
            if not self.fake:
                from adafruit_extended_bus import ExtendedI2C
                from adafruit_vl53l0x import VL53L0X
                from smbus import SMBus

                bus = SMBus(1)
                try:
                    bus.write_byte_data(0x29, 0xff, 0)
                    bus.write_byte_data(0x29, 0x80, 0)
                    identity = [bus.read_byte_data(0x29, r) for r in (0xc0, 0xc1, 0xc2)]
                    if identity != [0xee, 0xaa, 0x10]:
                        raise OSError(f"VL53L0X unexpected identity {identity}")
                finally:
                    bus.close()
                i2c = ExtendedI2C(1)
                tof = VL53L0X(i2c, io_timeout_s=1)
                tof.start_continuous()
            while not self.done.is_set():
                mm = 500 if self.fake else tof.range
                value = mm / 1000 if 0 < mm < 8190 else math.inf
                msg = Range(radiation_type=Range.INFRARED, field_of_view=math.radians(25.),
                            min_range=0.03, max_range=2.0, range=value)
                msg.header.frame_id = "tof"
                msg.header.stamp = self.node.get_clock().now().to_msg()
                self.range.publish(msg)
                self.node.seen("tof", valid=math.isfinite(value))
                self.done.wait(0.05)
        finally:
            if i2c is not None:
                i2c.deinit()

    def close(self):
        self.done.set()
        for t in self.threads:
            t.join(timeout=2.)
