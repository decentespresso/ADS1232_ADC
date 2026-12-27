import os
from pathlib import Path
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]


class SampleIntegrityTests(unittest.TestCase):
    def test_driver_against_simulated_adc(self):
        with tempfile.TemporaryDirectory() as work:
            binary = Path(work) / ("sample-integrity.exe" if os.name == "nt" else "sample-integrity")
            subprocess.run(
                [
                    os.environ.get("CXX", "g++"),
                    "-std=c++11", "-Wall", "-Wextra", "-Werror",
                    "-Itests/host", "-Iinclude",
                    "tests/host/sample_integrity.cpp", "src/ADS1232_ADC.cpp",
                    "-o", str(binary),
                ],
                cwd=ROOT, check=True,
            )
            subprocess.run([str(binary)], check=True, timeout=15)


if __name__ == "__main__":
    unittest.main()
