#!/usr/bin/env python3
"""Compile the X4-family drivers as an X4 Pro / X4 Classic build and check the beta quick refresh."""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
LIB = HERE.parents[1]
with tempfile.TemporaryDirectory(prefix="freeink-x4-beta-test-") as directory:
    root = Path(directory)
    for folder in ("src/driver", "src/bus", "src/lut", "include"):
        (root / folder).mkdir(parents=True, exist_ok=True)
    drivers = ("Ssd1677", "Uc8179", "Uc8279X4")
    for header in (LIB / "src/driver").glob("*.h"):
        shutil.copy2(header, root / "src/driver" / header.name)
    for name in drivers:
        shutil.copy2(LIB / f"src/driver/{name}Driver.cpp", root / f"src/driver/{name}Driver.cpp")
    for name in ("LgfxEpdConfig.h", "FreeInkDisplay.h", "GrayscaleCapabilities.h", "QuickRefresh.h"):
        shutil.copy2(LIB / "include" / name, root / "include" / name)
    shutil.copy2(LIB / "src/FreeInkDisplay.cpp", root / "src/FreeInkDisplay.cpp")
    for name in ("Ssd1677Luts.h", "Uc8279X3Luts.h", "UltraChipDirectGrayLuts.h", "X4ProTextAaLuts.h", "X4ProImageLuts.h"):
        shutil.copy2(LIB / f"src/lut/{name}", root / f"src/lut/{name}")
    for name in ("Arduino.h", "BoardConfig.h", "SPI.h", "esp_heap_caps.h", "sdkconfig.h"):
        shutil.copy2(HERE / "pro_stubs" / name, root / name)
    shutil.copy2(HERE / "pro_stubs/EpdBus.h", root / "src/bus/EpdBus.h")
    for device in ("FREEINK_DEVICE_X4PRO", "FREEINK_DEVICE_X4CLASSIC"):
        exe = root / device.lower()
        command = [os.environ.get("CXX", "c++"), "-std=c++17", "-Wall", "-Wextra",
                   "-Wno-unused-parameter", "-Wno-unused-function", "-DBOARD_HAS_PSRAM=1",
                   "-DARDUINO=1", f"-D{device}=1", "-I" + str(root), "-I" + str(root / "include"),
                   str(HERE / "test_x4_beta.cpp"), str(root / "src/FreeInkDisplay.cpp")]
        command += [str(root / f"src/driver/{name}Driver.cpp") for name in drivers]
        subprocess.run(command + ["-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True)
