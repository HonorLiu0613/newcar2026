import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from firmware.k230 import main as track


class Blob:
    def __init__(self, x=320, y=240, pixels=2000):
        self.center_x, self.center_y, self.count = x, y, pixels

    def cx(self):
        return self.center_x

    def cy(self):
        return self.center_y

    def pixels(self):
        return self.count

    def rect(self):
        return self.center_x - 25, self.center_y - 20, 50, 40

    def x(self): return self.rect()[0]
    def y(self): return self.rect()[1]
    def w(self): return self.rect()[2]
    def h(self): return self.rect()[3]
    def density(self): return self.count / (self.w() * self.h())


class TrackingTests(unittest.TestCase):
    def setUp(self):
        # 模拟 MicroPython ticks 的环绕，验证跨计时器回卷的丢失计时。
        self.tick_patch = patch.object(track.time, "ticks_diff", create=True,
                                       new=lambda a, b: ((a - b + 32768) % 65536) - 32768)
        self.tick_patch.start()
        self.addCleanup(self.tick_patch.stop)

    def confirm(self, tracker, candidates, start=0):
        self.assertIsNone(tracker.update(candidates, start))
        self.assertIsNone(tracker.update(candidates, start + 50))
        return tracker.update(candidates, start + 100)

    def test_select_largest_and_keep_identity(self):
        tracker = track.TargetTracker()
        result = self.confirm(tracker, [(1, Blob(pixels=4000)), (2, Blob(100, 100))])
        self.assertEqual(result[0], 1)
        result = tracker.update([(1, Blob(330)), (2, Blob(300, pixels=10000))], 150)
        self.assertEqual(result[:3], (1, 325, 240))

    def test_preferred_color(self):
        tracker = track.TargetTracker(2)
        result = self.confirm(tracker, [(1, Blob(pixels=10000)), (2, Blob(100, 100))])
        self.assertEqual(result[0], 2)

    def test_no_stale_coordinates_and_reconfirm(self):
        tracker = track.TargetTracker()
        self.confirm(tracker, [(1, Blob())])
        self.assertIsNone(tracker.update([], 150))
        self.assertIsNone(tracker.update([(1, Blob())], 200))
        self.assertIsNone(tracker.update([(1, Blob())], 250))
        self.assertIsNotNone(tracker.update([(1, Blob())], 300))

    def test_distant_same_color_cannot_steal_lock(self):
        tracker = track.TargetTracker()
        self.confirm(tracker, [(1, Blob(100))])
        self.assertIsNone(tracker.update([(1, Blob(500))], 150))
        self.assertEqual(tracker.raw_x, 100)

    def test_switch_only_after_loss_timeout(self):
        tracker = track.TargetTracker()
        self.confirm(tracker, [(1, Blob())])
        other = [(2, Blob(100, 100))]
        self.assertIsNone(tracker.update(other, 499))
        self.assertIsNone(tracker.update(other, 500))
        self.assertIsNone(tracker.update(other, 550))
        self.assertEqual(tracker.update(other, 600)[:3], (2, 100, 100))

    def test_timer_wraparound(self):
        tracker = track.TargetTracker()
        self.confirm(tracker, [(1, Blob())], 65300)
        self.assertIsNone(tracker.update([], 10))
        self.assertEqual(tracker.target_id, 1)
        tracker.update([], 300)
        self.assertEqual(tracker.target_id, 0)

    def test_frame_wire_format_and_clamp(self):
        self.assertEqual(track.make_target_frame((2, 320, 240, 12000), 1),
                         bytes.fromhex("AF 07 02 01 40 00 F0 0A 01 45 FA"))
        self.assertEqual(track.make_target_frame(None, 1),
                         bytes.fromhex("AF 07 00 00 00 00 00 00 01 08 FA"))
        frame = track.make_target_frame((1, -10, 9999, 999999), 1)
        self.assertEqual(frame[3:8], bytes((0, 0, 1, 223, 255)))
        self.assertEqual(track.make_target_frame((1, 10, 10, 800), 1)[7], 1)

    def test_fragmented_commands_noise_and_padded_stop(self):
        tracker = track.TargetTracker()
        control = track.CameraControl(tracker)
        control.update(b"noise\xaa\xaa\x55\x04", 0)
        self.assertEqual(control.session, 0)
        control.update(b"\x0a", 1)
        self.assertEqual(control.session, 10)
        self.confirm(tracker, [(1, Blob())], 50)
        control.update(bytes.fromhex("AA 55 04 0A"), 400)
        self.assertEqual(tracker.hits, 3)  # 续期不打断识别
        control.update(bytes.fromhex("AA 55 01 0B 00 00 00 00 00 00 AA 55 04 01"), 405)
        self.assertEqual((control.session, tracker.hits), (1, 0))
        control.update(None, 1605)
        self.assertEqual(control.session, 0)  # 停止命令丢失也能回待机
        control.update(bytes.fromhex("AA 55 03 0A AA 55 04 00"), 1700)
        self.assertEqual(control.session, 0)

    def test_board_entry_point_and_serial_replay(self):
        # 用红/橙 LAB 色样模拟摄像头，UART、时间和显示为替身，运行交付的 main()。
        red, orange = ((55, 72, 55), Blob(550)), ((72, 30, 74), Blob(90))
        scenes = [(None, [orange]), (b"\xaa", [red]), (b"\x55\x04\x01", [red]),
                  (None, [red]), (None, [red, orange]), (None, [])]
        scenes.extend([(None, [orange])] * 11)
        scenes.extend([(b"\xaa\x55\x01\x00", [red]), (None, [red])])
        clock = [0]
        command = [None]
        remaining = iter(scenes)

        def snapshot():
            clock[0] += 50
            image = Mock()
            if clock[0] <= 30 * 50:
                return image  # 曝光预热
            try:
                command[0], swatches = next(remaining)
            except StopIteration:
                raise KeyboardInterrupt

            def find_blobs(thresholds, **opts):
                l0, l1, a0, a1, b0, b1 = thresholds[0]
                return [blob for (l, a, b), blob in swatches
                        if l0 <= l <= l1 and a0 <= a <= a1 and b0 <= b <= b1
                        and blob.pixels() >= opts["pixels_threshold"]]
            image.find_blobs.side_effect = find_blobs
            return image

        uart_cls, sensor_cls = Mock(), Mock()
        sensor_cls.return_value.snapshot.side_effect = snapshot
        uart = uart_cls.return_value
        uart.read.side_effect = lambda size: command[0]
        sensor_module = SimpleNamespace(Sensor=sensor_cls)
        modules = {"machine": SimpleNamespace(UART=uart_cls, FPIOA=Mock()),
                   "media": SimpleNamespace(), "media.sensor": sensor_module,
                   "media.display": SimpleNamespace(Display=Mock()),
                   "media.media": SimpleNamespace(MediaManager=Mock())}
        with patch.dict(sys.modules, modules), patch.object(track.time, "ticks_ms", lambda: clock[0], create=True), \
             patch.object(track.time, "sleep_ms", create=True), patch.object(os, "exitpoint", create=True), \
             patch.object(os, "EXITPOINT_ENABLE_SLEEP", 1, create=True), patch("builtins.print"):
            track.main()
        frames = [call.args[0] for call in uart.write.call_args_list]
        self.assertEqual(len(frames), len(scenes) - 4)  # 启动前两张、停止后两张均静默
        ids = [f[2] for f in frames]
        self.assertEqual(ids[:4], [0, 0, 1, 0])
        self.assertEqual(ids[-2:], [2, 2])
        self.assertTrue(all(f[8] == 1 and f[9] == sum(f[1:9]) % 256 for f in frames))
        if os.environ.get("COLOR_TRACK_TEST_EXE"):
            with tempfile.TemporaryDirectory() as tmp:
                capture = Path(tmp, "camera.bin")
                capture.write_bytes(b"".join(frames))
                subprocess.run([os.environ["COLOR_TRACK_TEST_EXE"], str(capture)], check=True)


if __name__ == "__main__":
    unittest.main()
