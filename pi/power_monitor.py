#!/usr/bin/env python3
"""
WALL-E power monitor (Raspberry Pi 5, INA226 at 0x40 on I2C bus 1)

Wiring (see project notes):
  INA226 IN+ / IN-  : ESP32 5V feed through the stock 0.1 ohm shunt
  INA226 VBS        : 3S LiPo positive (via 100 ohm), reads battery voltage
  -> current = ESP32 current only, voltage = battery pack voltage

Setup:
  sudo apt install python3-smbus2        (or: pip install smbus2 in a venv)
  sudo raspi-config  -> Interface Options -> I2C -> enable
  i2cdetect -y 1                          (expect 0x40)

Run:
  python3 power_monitor.py
"""
import time
from collections import deque

I2C_BUS = 1
INA_ADDR = 0x40

SHUNT_OHMS = 0.1          # stock shunt; change if you swap the resistor
CURRENT_LSB = 0.00005     # 50 uA per bit
BUS_LSB_V = 0.00125       # 1.25 mV per bit (INA226 fixed)
CAL = int(0.00512 / (CURRENT_LSB * SHUNT_OHMS))  # 1024 for 0.1 ohm

REG_CONFIG, REG_SHUNT, REG_BUS, REG_POWER, REG_CURRENT, REG_CAL = 0x00, 0x01, 0x02, 0x03, 0x04, 0x05
# 16x averaging, 1.1 ms conversions, continuous shunt+bus
CONFIG = 0x4527

CELLS = 3
WARN_CELL_V = 3.50        # ~10.5 V pack: start returning to base
CRIT_CELL_V = 3.30        # ~9.9 V pack: stop and shut down
CUTOFF_CELL_V = 3.20      # never discharge below this

# Resting LiPo curve, volts per cell -> percent (highest first)
LIPO_CURVE = [
    (4.20, 100), (4.15, 95), (4.11, 90), (4.08, 85), (4.02, 80),
    (3.98, 75), (3.95, 70), (3.91, 65), (3.87, 60), (3.85, 55),
    (3.84, 50), (3.82, 45), (3.80, 40), (3.79, 35), (3.77, 30),
    (3.75, 25), (3.73, 20), (3.71, 15), (3.69, 10), (3.61, 5),
    (3.27, 0),
]


def cell_percent(v_cell: float) -> float:
    """Linear interpolation on the LiPo curve, clamped to 0..100."""
    if v_cell >= LIPO_CURVE[0][0]:
        return 100.0
    if v_cell <= LIPO_CURVE[-1][0]:
        return 0.0
    for (v_hi, p_hi), (v_lo, p_lo) in zip(LIPO_CURVE, LIPO_CURVE[1:]):
        if v_lo <= v_cell <= v_hi:
            return p_lo + (v_cell - v_lo) / (v_hi - v_lo) * (p_hi - p_lo)
    return 0.0


def pack_percent(v_pack: float, cells: int = CELLS) -> float:
    return cell_percent(v_pack / cells)


def battery_state(v_pack: float, cells: int = CELLS) -> str:
    vc = round(v_pack / cells, 3)
    if vc <= CRIT_CELL_V:
        return "CRITICAL"
    if vc <= WARN_CELL_V:
        return "LOW"
    return "OK"


class INA226:
    def __init__(self, bus=I2C_BUS, addr=INA_ADDR):
        from smbus2 import SMBus  # imported here so the maths can be tested anywhere
        self.bus = SMBus(bus)
        self.addr = addr
        self._write(REG_CONFIG, CONFIG)
        self._write(REG_CAL, CAL)

    def _write(self, reg, val):
        self.bus.write_i2c_block_data(self.addr, reg, [(val >> 8) & 0xFF, val & 0xFF])

    def _read(self, reg, signed=False):
        hi, lo = self.bus.read_i2c_block_data(self.addr, reg, 2)
        val = (hi << 8) | lo
        if signed and val & 0x8000:
            val -= 0x10000
        return val

    def bus_voltage(self) -> float:
        return self._read(REG_BUS) * BUS_LSB_V

    def current_a(self) -> float:
        return self._read(REG_CURRENT, signed=True) * CURRENT_LSB


def main():
    ina = INA226()
    window = deque(maxlen=10)  # ~10 s average smooths motor-induced sag
    print("time      pack_V  cell_V  batt_%  state     esp32_mA")
    while True:
        v = ina.bus_voltage()
        window.append(v)
        v_avg = sum(window) / len(window)
        ma = ina.current_a() * 1000
        print(f"{time.strftime('%H:%M:%S')}  {v_avg:6.2f}  {v_avg / CELLS:6.3f}  "
              f"{pack_percent(v_avg):5.0f}   {battery_state(v_avg):<8}  {ma:7.1f}")
        time.sleep(1)


if __name__ == "__main__":
    main()
