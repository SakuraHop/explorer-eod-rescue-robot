"""Exercise the actual camera packers and the embedded C receiver on the host."""
import ast
import itertools
import json
import os
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch


ROOT = Path(__file__).resolve().parents[1]
OPENMV = ROOT / "vision/openmv"
K230 = ROOT / "vision/k230/hostage-detection"


def load_helpers(path, names):
    """Load hardware-independent functions without initializing board-only modules."""
    tree = ast.parse(path.read_text(encoding="utf-8"))
    items = []
    for node in tree.body:
        if isinstance(node, ast.FunctionDef) and node.name in names:
            items.append(node)
        if isinstance(node, ast.Assign) and getattr(node.targets[0], "id", "") in {"HEADER1", "HEADER2", "FOOTER"}:
            items.append(node)
    tree.body = items
    namespace = {"struct": struct}
    exec(compile(tree, str(path), "exec"), namespace)
    return namespace


def arm_camera_frame():
    sensor, uart, image = Mock(), Mock(), Mock()
    sensor.snapshot.side_effect = [image, StopIteration()]
    blobs = []
    for x, y in [(163, 45), (179, 55), (315, 65)]:
        blob = Mock()
        blob.pixels.return_value = 6000
        blob.cx.return_value = x
        blob.cy.return_value = y
        blobs.append([blob])
    image.find_blobs.side_effect = blobs
    modules = {"sensor": sensor, "image": Mock(), "time": Mock(), "pyb": Mock()}
    modules["pyb"].UART.return_value = uart
    path = OPENMV / "识别靶心坐标.py"
    with patch.dict(sys.modules, modules):
        try:
            exec(compile(path.read_bytes(), str(path), "exec"), {})
        except StopIteration:
            pass
    uart.write.assert_called_once()
    return uart.write.call_args[0][0]


class CameraTests(unittest.TestCase):
    def test_front_mode_switch(self):
        sensor, uart, image = Mock(), Mock(), Mock()
        sensor.snapshot.side_effect = [image, image, image, StopIteration()]
        uart.any.side_effect = [0, 1, 1]
        uart.read.side_effect = [bytes([1]), bytes([0])]
        qr = Mock()
        qr.payload.return_value = "112"
        image.find_qrcodes.return_value = [qr]
        blob = Mock()
        blob.pixels.return_value = 5000
        blob.cx.return_value = 310
        blob.cy.return_value = 150
        image.find_blobs.side_effect = [[], [blob], []]
        modules = {"sensor": sensor, "image": Mock(), "time": Mock(), "pyb": Mock()}
        modules["pyb"].UART.return_value = uart
        path = OPENMV / "前端摄像头.py"
        with patch.dict(sys.modules, modules), self.assertRaises(StopIteration):
            exec(compile(path.read_bytes(), str(path), "exec"), {})
        code = bytes.fromhex("a3 b3 01 01 02 c3")
        green = bytes.fromhex("a3 b3 00 ff 00 c3")
        self.assertEqual([call[0][0] for call in uart.write.call_args_list], [code, green, code])

    def test_camera_to_stm32(self):
        front = load_helpers(OPENMV / "前端摄像头.py", {"task_packet"})
        for invalid in (None, "", "0", "001", "1A2", "1234", "111\n", "一二三"):
            self.assertIsNone(front["task_packet"](invalid))
        stream = bytearray()
        for digits in itertools.product("123", repeat=3):
            stream.extend(front["task_packet"]("".join(digits)))
        stream.extend(arm_camera_frame())

        k = load_helpers(next(K230.glob("*.py")), {"valid_box", "rescue_packet", "two_side_pad_param"})
        deployment = K230 / "mp_deployment_source"
        cfg = json.loads((deployment / "deploy_config.json").read_text(encoding="utf-8"))
        self.assertTrue((deployment / cfg["kmodel_path"]).is_file())
        labels = cfg["categories"]
        boxes = [[labels.index("cylinder"), .97, 340, 10, 360, 30],
                 [labels.index("cylinder"), .63, 0, 10, 8, 30],
                 [labels.index("cone"), .95, 100, 30, 140, 50]]
        invalid = [None, [], [99, .99, 0, 0, 60, 40],
                   [-1, .99, 0, 0, 60, 40], [0, .99, 650, 0, 690, 40]]
        stream.extend(k["rescue_packet"](invalid + boxes, labels, 640))
        stream.extend(k["rescue_packet"]([], labels, 640))
        self.assertEqual(sum(k["two_side_pad_param"]([319, 320], [320, 320])[2:4]), 1)

        self.run_host_test("protocol", bytes(stream))

    def test_route_and_peripherals(self):
        self.run_host_test("route", b"")

    def run_host_test(self, name, stream):
        cc = shutil.which(os.environ.get("CC", "gcc"))
        self.assertIsNotNone(cc, "Install a C99 compiler or set CC")
        firmware = Path("firmware/stm32f407")
        includes = [Path("tests/stubs"), firmware / "app", firmware / "board"]
        includes.extend(p.relative_to(ROOT) for p in (ROOT / firmware / "bsp").iterdir() if p.is_dir())
        with tempfile.TemporaryDirectory() as folder:
            exe = Path(folder) / (name + ".exe")
            env = os.environ.copy()
            env["PATH"] = str(Path(cc).parent) + os.pathsep + env["PATH"]
            subprocess.run([cc, "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror",
                            *["-I" + str(p) for p in includes], "tests/" + name + ".c",
                            "-o", exe, "-lm"], cwd=ROOT, check=True, env=env, timeout=60)
            subprocess.run([exe], input=stream, check=True, env=env, timeout=10)


if __name__ == "__main__":
    unittest.main()
