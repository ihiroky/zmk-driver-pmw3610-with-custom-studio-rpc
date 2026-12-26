#!/usr/bin/env python3
"""Check when the driver forces the PMW3610 into RUN mode, by reading the
simulated sensor's PERFORMANCE register.

Build the images with:
  west zmk-build tests/zmk-config --build-yaml tests/zmk-config/build-renode.yaml
"""

from __future__ import annotations

import os
import re
import sys
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
RENODE_DIR = Path(__file__).resolve().parent
PLATFORMS_DIR = RENODE_DIR / "platforms"

try:
    import renode_harness as rh
except ImportError:  # pragma: no cover - local-dev fallback
    sys.path.insert(
        0,
        str(REPO_ROOT / "dependencies/zmk-west-commands/scripts/lib/renode"),
    )
    import renode_harness as rh

PERFORMANCE = "0x11"
SENSOR = "sysbus.spi0.trackball"


def usb_platform() -> str:
    """The harness's USB platform, with the sensor wired as in
    xiao_pmw3610.repl. Its USBD model always reports VBUS as present."""
    path = Path(rh._materialize_real_repl(template_name="xiao_nrf52840_usb.repl"))
    text = path.read_text()
    for old, new in (
        (
            "twi0: I2C.NRF52840_I2C @ sysbus 0x40003000\n    -> nvic@0x3\n",
            "spi0: SPI.NRF52840_SPI @ sysbus 0x40003000\n"
            "    easyDMA: true\n    -> nvic@3\n\n"
            "trackball: SPI.PMW3610 @ spi0\n    MotionPin -> gpio1@14\n",
        ),
        (
            "gpio1: GPIOPort.NRF52840_GPIO @ sysbus 0x50000800\n",
            "gpio1: GPIOPort.NRF52840_GPIO_WithLatch @ sysbus 0x50000800\n"
            "    15 -> trackball@0\n",
        ),
    ):
        if text.count(old) != 1:
            raise AssertionError(f"the harness platform changed: {old!r} not found")
        text = text.replace(old, new)
    path.write_text(text)
    return str(path)


class RunHoldTestCase(unittest.TestCase):
    ARTIFACT = ""
    PORT_OFFSET = 0

    @classmethod
    def platform(cls) -> str:
        return str(PLATFORMS_DIR / "xiao_pmw3610.repl")

    @classmethod
    def setUpClass(cls):
        if not cls.ARTIFACT:
            raise unittest.SkipTest("base class")
        if os.environ.get("ZMK_RENODE_SPLIT_LINK", "none") != "none":
            raise unittest.SkipTest("single-board test; skipped for split runs")
        elf = REPO_ROOT / "build" / cls.ARTIFACT / "zephyr" / "zmk.elf"
        if not elf.is_file():
            raise unittest.SkipTest(f"firmware ELF not found at {elf}")
        renode = rh.find_or_install_renode()
        if not renode:
            raise unittest.SkipTest("Renode not available")

        port = 34000 + cls.PORT_OFFSET + os.getpid() % 1000
        cls.session = rh.RenodeSession(
            renode,
            PLATFORMS_DIR / "pmw3610_run_hold.resc",
            monitor_port=port,
            variables={
                "bin": f"@{elf}",
                "platform": f"@{cls.platform()}",
                "console_port": port + 1,
            },
            cwd=RENODE_DIR,
        )
        cls.addClassCleanup(cls.session.stop)
        cls.session.start(boot_wait=3.0)
        cls.console = cls.session.connect_uart(port + 1)
        # Release the active-low key. Time only advances in run_for().
        cls.key(False)

    @classmethod
    def mon(cls, command: str) -> str:
        return cls.session.mon.execute(command)

    @classmethod
    def key(cls, pressed: bool) -> None:
        """D0 is P0.02."""
        cls.mon(f"sysbus.gpio0 OnGPIO 2 {'false' if pressed else 'true'}")

    def run_for(self, seconds: float) -> None:
        """Advance virtual time and wait until it is done."""
        sock = self.session.mon.sock
        timeout = sock.gettimeout()
        marker = "virtual time advanced"
        sock.sendall(f'emulation RunFor "{seconds}"; echo "{marker}"\n'.encode())
        try:
            output = rh.wait_for_text(sock, f"{marker}\r", timeout=60)
        finally:
            sock.settimeout(timeout)
        self.assertIn(f"{marker}\r", output)

    def sensor(self, call: str) -> int:
        out = re.sub(r"\x1b\[[0-9;]*m", "", self.mon(f"{SENSOR} {call}"))
        values = re.findall(r"0x[0-9a-fA-F]+|\b\d+\b", out.replace(call, ""))
        self.assertTrue(values, f"no value from {call}: {out}")
        return int(values[-1], 0)

    def assert_run_held(self, held: bool) -> None:
        value = self.sensor(f"ReadRegister {PERFORMANCE}")
        self.assertEqual(value & 0xF0, 0xF0 if held else 0, f"register: 0x{value:02x}")

    def boot(self) -> None:
        self.run_for(1.5)
        self.assertGreaterEqual(self.sensor("PowerUpResetCount"), 1)


class DefaultTest(RunHoldTestCase):
    ARTIFACT = "renode"

    def test_run_mode_is_never_forced(self):
        self.boot()
        self.key(True)
        self.run_for(1)
        self.assertEqual(self.sensor(f"WriteCountTo 0 {PERFORMANCE}"), 0)


class ForceAwakeTest(RunHoldTestCase):
    ARTIFACT = "renode-force-awake"
    PORT_OFFSET = 1000

    def test_hold_follows_keyboard_activity(self):
        self.boot()
        self.assert_run_held(True)
        self.run_for(4)
        self.assert_run_held(False)

        self.key(True)
        self.run_for(1)
        self.assert_run_held(True)
        self.run_for(1.5)
        self.key(False)
        self.run_for(2)  # past the key press's timeout, not the release's
        self.assert_run_held(True)
        self.run_for(3)
        self.assert_run_held(False)

        # Activity while RUN mode is held must not cause further writes.
        self.assertEqual(self.sensor(f"WriteCountTo 0 {PERFORMANCE}"), 4)


class ForceAwakeSleepTest(RunHoldTestCase):
    ARTIFACT = "renode-force-awake-sleep"
    PORT_OFFSET = 2000

    def test_sleep_releases_hold(self):
        self.boot()
        self.assert_run_held(True)
        self.run_for(8)
        self.assert_run_held(False)
        # The CPU stops in System OFF.
        symbol = self.mon("sysbus FindSymbolAt `sysbus.cpu PC`")
        self.assertIn("poweroff", symbol)


class UsbHoldTest(RunHoldTestCase):
    ARTIFACT = "renode-usb-hold"
    PORT_OFFSET = 3000

    @classmethod
    def platform(cls) -> str:
        path = usb_platform()
        cls.addClassCleanup(os.unlink, path)
        return path

    def test_hold_continues_while_idle_on_usb_power(self):
        self.boot()
        self.assert_run_held(True)
        self.run_for(5)
        self.assert_run_held(True)
        self.assertEqual(self.sensor(f"WriteCountTo 0 {PERFORMANCE}"), 1)


if __name__ == "__main__":
    unittest.main(verbosity=2)
