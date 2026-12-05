#!/usr/bin/env python3
"""Hardware check and position detection for the bumpers and the ToF sensors (run on the Pi).

  python3 tools/hw_detect.py            # full flow: bus check, bumpers, ToF
  python3 tools/hw_detect.py --check    # only the bus / pin check, no interaction
  python3 tools/hw_detect.py --skip-bumpers | --skip-tof

No keyboard input is needed during detection. The script names a position and waits:
  bumpers: press and hold that switch until it is confirmed, then release it
  ToF:     hold a hand ~2-5 cm in front of that sensor until it is confirmed, then take it away
The result (GPIO and mux channel per position) is printed and written to ~/bungy_hw_map.yaml.
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..', 'robot_ws', 'src', 'bungy_bringup', 'bungy_bringup'))
from vl53l4cd import ADDRESS, STATUS_TEXT, VL53L4CD, I2CDevice, Mux  # noqa: E402

BUS = 6
BUMPER_GPIOS = [5, 6, 16, 26]
POSITIONS = ['front-left', 'front-right', 'rear-left', 'rear-right']
TIMEOUT = 60.0
OUT = os.path.expanduser('~/bungy_hw_map.yaml')


def say(msg=''):
    print(msg, flush=True)


def probe(bus, addr):
    try:
        d = I2CDevice(bus, addr)
    except OSError as e:
        return 'driver' if e.errno == 16 else None  # EBUSY: a kernel driver owns the address
    try:
        d.read(1)
        return 'ok'
    except OSError:
        return None
    finally:
        d.close()


# --- I2C -------------------------------------------------------------------------------------
def check_bus():
    say(f'== I2C bus {BUS} ==')
    ok = True
    for addr, name in ((0x28, 'BNO055 IMU'), (0x40, 'INA219 battery'), (0x70, 'TCA9548A mux')):
        r = probe(BUS, addr)
        ok &= r is not None
        say(f'  0x{addr:02x} {name:16s} {"found" if r else "MISSING"}'
            f'{" (kernel driver)" if r == "driver" else ""}')
    return ok


def find_tofs():
    """Returns {channel: VL53L4CD} for every mux channel with a working sensor."""
    mux = Mux(BUS)
    if not mux.present():
        say('  mux not reachable, cannot look for ToF sensors')
        return {}
    say(f'  mux mode: {"kernel i2c-mux overlay" if mux.kernel else "userspace channel select"}')
    tofs = {}
    for ch in range(8):
        bus = mux.bus_for(ch)
        if probe(bus, ADDRESS) is None:
            say(f'  ch{ch}: -')
            continue
        try:
            s = VL53L4CD(bus)
            if not mux.kernel:
                s.select = (lambda c=ch: mux.bus_for(c))
            s.init()
            s.start()
            d, st = s.read()
            tofs[ch] = s
            say(f'  ch{ch}: VL53L4CD ok, {d} mm ({STATUS_TEXT[st]})')
        except Exception as e:  # noqa: BLE001
            say(f'  ch{ch}: device at 0x29 but init failed: {e}')
    return tofs


# --- bumpers ---------------------------------------------------------------------------------
def open_bumpers():
    import gpiod  # libgpiod 2.x (python3-libgpiod on Ubuntu 26.04)
    from gpiod.line import Bias, Direction
    return gpiod.request_lines(
        '/dev/gpiochip0', consumer='hw_detect',
        config={tuple(BUMPER_GPIOS): gpiod.LineSettings(direction=Direction.INPUT,
                                                        bias=Bias.PULL_UP)})


def read_bumpers(lines):
    from gpiod.line import Value
    vals = [int(v == Value.ACTIVE) for v in lines.get_values(BUMPER_GPIOS)]
    return dict(zip(BUMPER_GPIOS, vals))  # 0 = released (NC closed), 1 = pressed


def check_bumpers(lines):
    say('== Bumper inputs (pull-up, 0 = released) ==')
    v = read_bumpers(lines)
    for g in BUMPER_GPIOS:
        say(f'  GPIO{g:<2d} {v[g]} {"released" if v[g] == 0 else "PRESSED or wire open"}')
    return all(x == 0 for x in v.values())


def detect_bumpers(lines):
    say('\n== Bumper detection ==')
    result = {}
    for pos in POSITIONS:
        say(f'  Press and hold the {pos.upper()} switch ...')
        end = time.monotonic() + TIMEOUT
        found, since = None, None
        while time.monotonic() < end:
            pressed = [g for g, x in read_bumpers(lines).items() if x == 1]
            cand = pressed[0] if len(pressed) == 1 else None
            if cand is not None and cand == found:
                if time.monotonic() - since > 0.3:
                    break
            else:
                found, since = cand, time.monotonic()
            time.sleep(0.01)
        else:
            say(f'  {pos}: no single switch pressed within {TIMEOUT:.0f} s, skipped')
            continue
        dup = [p for p, g in result.items() if g == found]
        say(f'  {pos}: GPIO{found}' + (f'  WARNING: same switch as {dup[0]}' if dup else ''))
        result[pos] = found
        say('  release it')
        while any(read_bumpers(lines).values()):
            time.sleep(0.01)
        time.sleep(0.3)
    return result


# --- ToF -------------------------------------------------------------------------------------
def read_all(tofs):
    out = {}
    for ch, s in tofs.items():
        try:
            d, st = s.read(0.5)
            out[ch] = d if st in (0, 3) else 9999  # 3 = below min distance: very close, counts
        except Exception:  # noqa: BLE001
            out[ch] = 9999
    return out


def detect_tofs(tofs, near_mm=80):
    say('\n== ToF detection ==')
    base = {ch: [] for ch in tofs}
    for _ in range(10):
        for ch, d in read_all(tofs).items():
            base[ch].append(d)
    base = {ch: sorted(v)[len(v) // 2] for ch, v in base.items()}
    say('  baseline: ' + ', '.join(f'ch{c}={d} mm' for c, d in base.items()))
    blocked = [c for c, d in base.items() if d < near_mm]
    if blocked:
        say(f'  WARNING: ch{blocked} already see something closer than {near_mm} mm; '
            'clear the area or they cannot be detected')
    result = {}
    for pos in POSITIONS:
        say(f'  Hold a hand 2-5 cm in front of the {pos.upper()} ToF sensor ...')
        end = time.monotonic() + TIMEOUT
        hits = {}
        while time.monotonic() < end:
            near = [c for c, d in read_all(tofs).items() if d < near_mm and c not in blocked]
            ch = near[0] if len(near) == 1 else None
            hits = {ch: hits.get(ch, 0) + 1} if ch is not None else {}
            if hits.get(ch, 0) >= 5:
                break
        else:
            say(f'  {pos}: no single sensor covered within {TIMEOUT:.0f} s, skipped')
            continue
        dup = [p for p, c in result.items() if c == ch]
        say(f'  {pos}: mux channel {ch}' + (f'  WARNING: same sensor as {dup[0]}' if dup else ''))
        result[pos] = ch
        say('  take the hand away')
        while any(read_all(tofs)[c] < near_mm for c in [ch]):
            pass
        time.sleep(0.3)
    return result


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--check', action='store_true', help='bus and pin check only')
    ap.add_argument('--skip-bumpers', action='store_true')
    ap.add_argument('--skip-tof', action='store_true')
    a = ap.parse_args()

    bus_ok = check_bus()
    tofs = {} if a.skip_tof else find_tofs()
    lines = None if a.skip_bumpers else open_bumpers()
    bump_ok = True if lines is None else check_bumpers(lines)
    say(f'\nsummary: I2C {"ok" if bus_ok else "PROBLEM"}, ToF sensors found: {len(tofs)}/4, '
        f'bumpers {"ok" if bump_ok else "PROBLEM (a switch reads pressed / open)"}')
    if a.check:
        return 0 if bus_ok and len(tofs) == 4 and bump_ok else 1

    bumpers = detect_bumpers(lines) if lines is not None and bump_ok else {}
    tof_map = detect_tofs(tofs) if tofs else {}
    for s in tofs.values():
        s.stop()

    text = '# written by tools/hw_detect.py\nbumper_gpio:\n'
    text += ''.join(f'  {p}: {g}\n' for p, g in bumpers.items())
    text += 'tof_mux_channel:\n' + ''.join(f'  {p}: {c}\n' for p, c in tof_map.items())
    with open(OUT, 'w') as f:
        f.write(text)
    say(f'\n{text}\nwritten to {OUT}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
