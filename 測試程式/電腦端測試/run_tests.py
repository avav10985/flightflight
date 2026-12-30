# 電腦端測試:不用接硬體,用 zig 內附的 C++ 編譯器直接編 .ino 來跑
# 用法(在專案根目錄):D:\platformio\penv\Scripts\python.exe 測試程式\電腦端測試\run_tests.py
import subprocess, sys, tempfile
from pathlib import Path

here = Path(__file__).resolve().parent
root = here.parents[1]
fc_ino = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else root / "Drone_FC_Full" / "Drone_FC_Full.ino"
HEADERS = ["Arduino", "Wire", "SPI", "RF24", "MPU6050", "ESP32Servo", "Preferences", "TinyGPSPlus", "Adafruit_BMP280", "esp_task_wdt"]

sys.stdout.reconfigure(encoding="utf-8")
bad = 0
with tempfile.TemporaryDirectory() as tmp:
    tmp = Path(tmp)
    for h in HEADERS:
        (tmp / f"{h}.h").write_text('#include "arduino_stub.h"\n')
    for name in ("test_fc", "test_fc_flight", "test_fc_crsf", "test_tx"):
        exe = tmp / f"{name}.exe"
        cmd = [sys.executable, "-m", "ziglang", "c++", "-std=c++17", "-O1", "-w", "-I", here, "-I", tmp,
               "-I", root / "Ground_TX_OOP", f'-DFC_INO="{fc_ino.as_posix()}"', here / f"{name}.cpp", "-o", exe]
        if subprocess.run([str(c) for c in cmd]).returncode:
            print(name, "編譯失敗"); bad += 1; continue
        r = subprocess.run([str(exe)], capture_output=True, timeout=120)
        print(f"===== {name} =====\n" + r.stdout.decode("utf-8", "replace"))
        bad += r.returncode != 0
sys.exit(bad)
