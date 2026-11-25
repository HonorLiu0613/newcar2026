import os
import struct
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, call, patch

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
        tracker = track.TargetTracker(1)
        result = self.confirm(tracker, [(1, Blob(pixels=4000)), (1, Blob(100, 100))])
        self.assertEqual(result[0], 1)
        result = tracker.update([(1, Blob(330)), (2, Blob(300, pixels=10000))], 150)
        self.assertEqual(result[:3], (1, 325, 240))

    def test_preferred_color(self):
        tracker = track.TargetTracker(2)
        result = self.confirm(tracker, [(1, Blob(pixels=10000)), (2, Blob(100, 100))])
        self.assertEqual(result[0], 2)

    def test_no_stale_coordinates_and_reconfirm(self):
        tracker = track.TargetTracker(1)
        self.confirm(tracker, [(1, Blob())])
        self.assertIsNone(tracker.update([], 150))
        self.assertIsNone(tracker.update([(1, Blob())], 200))
        self.assertIsNone(tracker.update([(1, Blob())], 250))
        self.assertIsNotNone(tracker.update([(1, Blob())], 300))

    def test_distant_same_color_cannot_steal_lock(self):
        tracker = track.TargetTracker(1)
        self.confirm(tracker, [(1, Blob(100))])
        self.assertIsNone(tracker.update([(1, Blob(500))], 150))
        self.assertEqual(tracker.raw_x, 100)

    def test_independent_acquisition_loss_and_recovery(self):
        tracker = track.ColorPairTracker()
        pair = [(1, Blob(510, 200)), (2, Blob(90, 300))]
        for t in (0, 50, 100):
            red, orange = tracker.update(pair, t)
        self.assertEqual((red[:3], orange[:3]), ((1, 510, 200), (2, 90, 300)))
        self.assertEqual(tracker.update(pair[1:], 150), (None, orange))
        self.assertEqual(tracker.update(pair, 200), (None, orange))
        self.assertEqual(tracker.update(pair, 250), (None, orange))
        self.assertEqual(tracker.update(pair, 300), (red, orange))

    def test_timer_wraparound(self):
        tracker = track.TargetTracker(1)
        self.confirm(tracker, [(1, Blob())], 65300)
        self.assertIsNone(tracker.update([], 10))
        self.assertEqual(tracker.target_id, 1)
        tracker.update([], 300)
        self.assertEqual(tracker.target_id, 0)

    def test_frame_wire_format_and_clamp(self):
        both = ((1, 480, 240, 12000), (2, 160, 240, 800))
        self.assertEqual(track.make_color_frame(both, 1),
                         bytes.fromhex("AF 08 01 03 01 E0 00 F0 00 A0 00 F0 6D FA"))
        self.assertEqual(track.make_color_frame((None, None), 1),
                         bytes.fromhex("AF 08 01 00 00 00 00 00 00 00 00 00 09 FA"))
        frame = track.make_color_frame(((1, -10, 9999, 800), None), 1)
        self.assertEqual(frame[3:12], bytes((1, 0, 0, 0, 1, 0, 0, 0, 0)))

    def test_uart_y_uses_arm_direction(self):
        for image_y, wire_y in ((0, 479), (120, 360), (228, 252), (240, 240),
                                (252, 228), (360, 120), (479, 1)):
            with self.subTest(image_y=image_y):
                pair = ((1, 520, image_y, 1000), (2, 120, image_y, 1200))
                frame = track.make_color_frame(pair, 7)
                self.assertEqual(struct.unpack(">4H", frame[4:12]), (520, wire_y, 120, wire_y))

    def test_fragmented_commands_noise_and_padded_stop(self):
        tracker = track.TargetTracker(1)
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
        red, orange = ((55, 72, 55), Blob(550, 120)), ((72, 30, 74), Blob(90, 360))
        scenes = [(None, [orange]), (b"\xaa", [red]), (b"\x55\x04\x01", [red])]
        scenes.extend([(None, [red])] * 2)
        scenes.extend([(None, [red, orange])] * 8)
        moved_orange = (orange[0], Blob(160, 430))
        scenes.extend([(b"\xaa\x55\x04\x01", [red, moved_orange]), (None, [red, moved_orange]),
                       (None, [moved_orange]), (None, [])])
        scenes.extend([(None, [orange])] * 5)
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
        fpioa_cls = Mock()
        modules = {"machine": SimpleNamespace(UART=uart_cls, FPIOA=fpioa_cls),
                   "media": SimpleNamespace(), "media.sensor": sensor_module,
                   "media.display": SimpleNamespace(Display=Mock()),
                   "media.media": SimpleNamespace(MediaManager=Mock())}
        with patch.dict(sys.modules, modules), patch.object(track.time, "ticks_ms", lambda: clock[0], create=True), \
             patch.object(track.time, "sleep_ms", create=True), patch.object(os, "exitpoint", create=True), \
             patch.object(os, "EXITPOINT_ENABLE_SLEEP", 1, create=True), patch("builtins.print"):
            track.main()
        self.assertEqual(fpioa_cls.return_value.set_function.call_args_list,
                         [call(track.UART_TX_PIN, fpioa_cls.UART2_TXD),
                          call(track.UART_RX_PIN, fpioa_cls.UART2_RXD)])
        uart_cls.assert_called_once_with(uart_cls.UART2, baudrate=115200, bits=uart_cls.EIGHTBITS,
                                         parity=uart_cls.PARITY_NONE, stop=uart_cls.STOPBITS_ONE,
                                         timeout=0)
        frames = [call.args[0] for call in uart.write.call_args_list]
        self.assertEqual(len(frames), len(scenes) - 4)  # 启动前两张、停止后两张均静默
        masks = [f[3] for f in frames]
        self.assertEqual([mask for i, mask in enumerate(masks) if i == 0 or masks[i-1] != mask],
                         [0, 1, 3, 2, 0, 2])
        self.assertTrue(all(f[2] == 1 and f[12] == sum(f[1:12]) % 256 for f in frames))
        if os.environ.get("COLOR_TRACK_TEST_EXE"):
            with tempfile.TemporaryDirectory() as tmp:
                capture = Path(tmp, "camera.bin")
                capture.write_bytes(b"".join(frames))
                subprocess.run([os.environ["COLOR_TRACK_TEST_EXE"], str(capture)], check=True)


if __name__ == "__main__":
    unittest.main()
