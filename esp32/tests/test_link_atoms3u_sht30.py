from pathlib import Path
import os
import shlex
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]


class AtomS3USht30Test(unittest.TestCase):
    def test_sht30_crc_and_temperature_range(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            executable = Path(temp_dir) / "atoms3u_sht30"
            command = [
                *shlex.split(os.environ.get("CC", "cc")),
                "-std=c11",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-I",
                str(ROOT / "main"),
                str(ROOT / "tests/atoms3u_sht30_harness.c"),
                "-lm",
                "-o",
                str(executable),
            ]
            compiled = subprocess.run(command, capture_output=True, text=True)
            self.assertEqual(compiled.returncode, 0, compiled.stdout + compiled.stderr)
            result = subprocess.run([str(executable)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_sensors_read_is_advertised_and_dispatched_under_same_gate(self):
        noise = (ROOT / "main/noise_control.cpp").read_text()
        start = noise.index("#if CONFIG_HOMEHUB_ATOMS3U_SHT30")
        command = noise[start:noise.index("#endif", start)]
        self.assertIn('add_command(commands, "sensors.read"', command)

        app = (ROOT / "main/app.c").read_text()
        start = app.index("static cJSON *on_ws_command(")
        dispatch = app[start:app.index("unsupported command", start)]
        gate = "#if CONFIG_HOMEHUB_ATOMS3U_SHT30"
        self.assertIn(gate, dispatch)
        block = dispatch[dispatch.index(gate):]
        self.assertIn('"sensors.read"', block[:block.index("#endif")])
        self.assertIn("atoms3u_sht30_command()", block[:block.index("#endif")])


if __name__ == "__main__":
    unittest.main()
