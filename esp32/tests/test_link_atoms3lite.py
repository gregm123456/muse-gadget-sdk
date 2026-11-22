from pathlib import Path
import os
import shlex
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]


class AtomS3LiteProfileTest(unittest.TestCase):
    def test_sht30_crc_and_temperature_range(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            executable = Path(temp_dir) / "atoms3lite_sht30"
            command = [
                *shlex.split(os.environ.get("CC", "cc")),
                "-std=c11",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-I",
                str(ROOT / "main"),
                str(ROOT / "tests/atoms3lite_sht30_harness.c"),
                "-lm",
                "-o",
                str(executable),
            ]
            compiled = subprocess.run(command, capture_output=True, text=True)
            self.assertEqual(compiled.returncode, 0, compiled.stdout + compiled.stderr)
            result = subprocess.run([str(executable)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_sensors_read_and_led_set_are_advertised_and_dispatched(self):
        noise = (ROOT / "main/noise_control.cpp").read_text()
        self.assertIn('#if CONFIG_HOMEHUB_ATOMS3LITE_SHT30\n    add_command(commands, "sensors.read"', noise)
        self.assertIn('#if CONFIG_MUSE_BOARD_M5STACK_ATOMS3_LITE\n    cJSON *led_required', noise)
        self.assertIn('add_command(commands, "led.set"', noise)

        app = (ROOT / "main/app.c").read_text()
        dispatch = app[app.index("static cJSON *on_ws_command("):]
        self.assertIn("atoms3lite_sht30_command()", dispatch)
        self.assertIn('strcmp(command, "led.set") == 0', dispatch)
        for color in ("off", "blue", "red"):
            self.assertIn(f'"{color}"', dispatch)
        self.assertIn("ATOMS3LITE_LED_BLUE", dispatch)
        self.assertNotIn("ATOMS3LITE_LED_GREEN", dispatch)

    def test_headless_profile_uses_hold_to_record_without_call_stack(self):
        board = (ROOT / "components/muse/boards/board_m5stack_atoms3lite.c").read_text()
        app = (ROOT / "components/muse/muse_app.c").read_text()
        profile = (ROOT / "devices/sdkconfig.muse-m5stack-atoms3lite").read_text()
        self.assertIn(".headless = true", board)
        self.assertIn("if (!board->headless)", app)
        self.assertIn("CONFIG_MUSE_VOICE_NOTE_TOGGLE=n", profile)
        self.assertIn("CONFIG_MUSE_REALTIME_VOICE=n", profile)
        self.assertIn("CONFIG_MUSE_HATCH=n", profile)
        self.assertIn("CONFIG_HOMEHUB_LED_BACKEND_NONE=y", profile)
        self.assertIn(".i2c_port = I2C_NUM_1", (ROOT / "main/atoms3lite_sht30.c").read_text())
        input_code = (ROOT / "components/muse/muse_input.c").read_text()
        self.assertIn("#if CONFIG_MUSE_BOARD_M5STACK_ATOMS3_LITE\n    return;", input_code)


if __name__ == "__main__":
    unittest.main()
