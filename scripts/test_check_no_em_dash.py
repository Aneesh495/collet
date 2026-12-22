"""Exercise the actual source lint in an isolated fixture tree."""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest


class SourceLintTests(unittest.TestCase):
    def run_with(self, payload):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "scripts").mkdir()
            script = root / "scripts/check_no_em_dash.py"
            shutil.copyfile(Path(__file__).with_name(script.name), script)
            (root / "source.gleam").write_bytes(payload)
            return subprocess.run([sys.executable, str(script)], text=True,
                                  capture_output=True, check=False)

    def test_valid_source_and_forbidden_character(self):
        self.assertEqual(self.run_with(b"hello").returncode, 0)
        run = self.run_with(("hello" + chr(0x2014)).encode())
        self.assertEqual(run.returncode, 1)
        self.assertIn("source.gleam:1:", run.stdout)

    def test_invalid_utf8_is_not_a_success(self):
        run = self.run_with(b"abc" + bytes([255]))
        self.assertEqual(run.returncode, 1, run.stdout)
        self.assertIn("invalid UTF-8", run.stdout)


if __name__ == "__main__":
    unittest.main()
