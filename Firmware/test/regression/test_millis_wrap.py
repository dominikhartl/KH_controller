"""Exercise the firmware wait conditions with an ESP32-width clock."""
from pathlib import Path
import re
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
source = (root / "src/main.cpp").read_text()
waits = re.findall(r"unsigned long ((?:dwell|pause|settle|mix)(?:End|Start)) = millis\(\)([^;]*);\s*while \(([^\n]+)\) \{", source)
assert len(waits) == 6, f"Expected six measurement/calibration waits, got {len(waits)}"
code = """#include <cassert>
#include <cstdint>
uint32_t tick;
uint32_t millis() { return tick; }
bool abortRequested = false;
const uint32_t pauseMs = 3500, PROBE_SETTLE_MS = 3500;
const uint32_t cachedMixDelay = 3500, thisMixDelay = 3500;
struct Step { uint32_t dwellMs; } prog[] = {{3500}};
int i = 0;
int main() {
"""
for name, suffix, condition in waits:
    code += f"""
  for (uint32_t start : {{uint32_t(1000), UINT32_MAX - 1000}}) {{
    tick = start;
    uint32_t {name} = millis(){suffix};
    uint32_t elapsed = 0;
    while ({condition}) {{
      tick += 250;
      elapsed += 250;
      assert(elapsed <= 3500);
    }}
    assert(elapsed == 3500);
  }}
"""
code = "#include <initializer_list>\n" + code + "}\n"
with tempfile.TemporaryDirectory() as directory:
    path = Path(directory)
    (path / "test.cpp").write_text(code)
    subprocess.run(["c++", "-std=c++11", str(path / "test.cpp"), "-o", str(path / "test")], check=True)
    subprocess.run([str(path / "test")], check=True)
print("Measurement/calibration waits preserve duration across millis wrap")
