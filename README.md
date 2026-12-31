# EEG-Terminal-Moniter

# TH21A Terminal Monitor for Raspberry Pi Zero W

A lightweight, headless data logger and live ASCII oscilloscope for the TH21A EEG headband. Designed specifically to run on a barebones Raspberry Pi Zero W over SSH or a standalone monitor without dropping Bluetooth packets.

## Features
* **Zero Desktop Overhead:** Runs purely in the terminal using standard output, avoiding the heavy CPU and RAM penalties of GTK/Pygame on a single-core Pi.
* **Live ASCII Oscilloscope:** Draws a live, scrolling waveform directly in the console (`--ascii` flag).
* **CSV Logging:** Automatically logs 250 Hz packet data, counter drops, and battery voltage to `~/EEG`.
* **Low-Power Optimized:** Designed to run with Wi-Fi disabled and USB hubs unplugged to prevent Pi Zero W brownouts and boot loops.

## Hardware Requirements
* Raspberry Pi Zero W (or newer)
* MicroSD Card (8GB+), flashed with **Raspberry Pi OS Lite (32-bit)**
* 5V Wall Charger (Do not run from a weak PC USB port or use an unpowered USB hub)
* TH21A Headband (Original hydrogel electrodes)

## Setup & Execution
1. Flash **Raspberry Pi OS Lite (32-bit)**. *Do not use the 64-bit or Full Desktop versions on a Pi Zero W.*
2. Once booted and configured, copy `eeg.py` to your Pi. 
3. Run the script with the ASCII viewer for a set duration:
   ```bash
   python3 eeg.py --ascii --seconds 60

   ### 2. `eeg.py` (Fully Merged)
This is your complete script with the `TerminalOscillator` class, the `--ascii` flag, and the rendering logic seamlessly integrated so you don't have to splice it yourself.

```python
#!/usr/bin/python3
"""TH21A • local packet recorder for Raspberry Pi OS.

Run with /usr/bin/python3 eeg.py --ascii --seconds 60
Use --terminal to omit the live window entirely. Esc, Q or Ctrl+C ends the capture.
No internet or pip needed. Requires BlueZ, Python 3 and python3-gi.
CSV is saved under ~/EEG.
"""
import argparse
import csv
import math
import os
import signal
import struct
import sys
import time
from collections import deque
from datetime import datetime
from pathlib import Path

ADDRESS = 'D1:BB:29:AD:19:0B'
NAME = 'TH21A_' + ADDRESS.replace(':', '')
BASE = '-43e6-47b7-9cb0-5fc21d4ae340'
SERVICE, RX, TX = ('8653000' + suffix + BASE for suffix in 'abc')
ADAPTER, DEVICE = 'org.bluez.Adapter1', 'org.bluez.Device1'
SVC, CHAR = 'org.bluez.GattService1', 'org.bluez.GattCharacteristic1'
PROPS = 'org.freedesktop.DBus.Properties'
LIMITS = (-8388608, 8388607)
HZ = 250
COMMANDS = {key: b'CTRL' + struct.pack('>HH', 3, n)
            for key, n in [('info', 5), ('start', 3), ('stop', 4)]}

def decode(b):
    if len(b) < 12 or b[:4] != b'DATA':
        raise ValueError('bad header')
    typ = int.from_bytes(b[4:6], 'big')
    size = int.from_bytes(b[8:12], 'little')
    if size + 12 != len(b):
        raise ValueError('bad packet size')
    if typ == 1 and size == 32:
        return 'info', b[12:44].split(b'\0', 1)[0].rstrip()
    if typ != 2 or size != 80:
        raise ValueError('unexpected packet type')
    battery_mv = int.from_bytes(b[82:84], 'little')
    samples = []
    for i in range(12, 82, 7):
        count = int.from_bytes(b[i:i+3], 'little', signed=True)
        counter = int.from_bytes(b[i+5:i+7], 'little')
        samples.append((counter, count, b[i+3], battery_mv))
    return 'samples', samples

class Capture:
    def __init__(self, folder):
        self.folder = Path(folder)
        self.file = self.path = self.last = None
        self.index = self.total = self.missing = self.limited = 0
        self.duplicates = self.bad = 0
        self.recent = deque(maxlen=3*HZ)
        self.battery = 0

    def open(self):
        self.folder.mkdir(mode=0o700, parents=True, exist_ok=True)
        stamp = datetime.now().strftime('%Y%m%d-%H%M%S-%f')
        path = self.folder / ('TH21A-' + stamp + '.csv')
        with_perms = lambda name, flags: os.open(name, flags, 0o600)
        self.file = open(path, 'x', encoding='utf-8', newline='', opener=with_perms)
        self.path = path
        self.writer = csv.writer(self.file)
        self.writer.writerow(['elapsed_s_at_250hz', 'counter', 'raw_counts',
                              'marker', 'battery_mv', 'at_limit', 'missing_before'])
        print('Saving locally to', self.path, flush=True)

    def accept(self, samples):
        if self.file is None:
            self.open()
        for counter, value, marker, battery in samples:
            step = 1 if self.last is None else (counter-self.last) & 0xffff
            if step == 0:
                self.duplicates += 1
                continue
            if step > 32768:
                raise RuntimeError('Counter jumped backwards.')
            if self.last is not None:
                self.index += step
            self.missing += step-1
            self.last = counter
            self.battery = battery
            self.total += 1
            edge = int(value in LIMITS)
            self.limited += edge
            self.recent.append((self.index, value))
            self.writer.writerow([f'{self.index/HZ:.3f}', counter, value, marker, battery, edge, step-1])

    def state(self):
        if not self.recent:
            return 'Waiting for packets'
        tail = [v for i, v in self.recent if self.index-i < HZ]
        hits = sum(v in LIMITS for v in tail)
        if hits == len(tail):
            return 'At input limit'
        if hits:
            return 'Clipping'
        if min(tail) == max(tail):
            return 'Constant input'
        return 'Varying input'

    def close(self):
        if self.file and not self.file.closed:
            self.file.close()

    def summary(self):
        pct = 100*self.limited/max(1, self.total)
        return (f'{self.total:,} samples   |   {self.missing:,} missing   |   '
                f'{pct:.1f}% at limit   |   {self.bad} invalid packets')

class TerminalOscillator:
    """Lightweight ASCII waveform oscillator drawn directly in the terminal."""
    def __init__(self, width=64, height=11):
        self.width = width
        self.height = height
        self.stopped = False

    def draw(self, cap, elapsed, seconds, done=False):
        pts = [v for i, v in cap.recent if cap.index - i <= 3 * HZ]
        if not pts:
            return
        step = max(1, len(pts) / self.width)
        cols = [pts[min(len(pts) - 1, int(k * step))] for k in range(self.width)]
        lo, hi = min(cols), max(cols)
        span = max(50, hi - lo)

        grid = [[' '] * self.width for _ in range(self.height)]
        for x, val in enumerate(cols):
            y = int((hi - val) / span * (self.height - 1))
            y = max(0, min(self.height - 1, y))
            grid[y][x] = '█' if val not in LIMITS else '!'

        status = cap.state() if cap.total else 'Waiting'
        header = (f"TH21A • {elapsed:5.1f}/{seconds}s | "
                  f"Samples: {cap.total:,} | Missing: {cap.missing} | "
                  f"State: {status}")
        lines = [
            "\033[H\033[J",
            header,
            f"Max: {hi:,} counts",
            "┌" + "─" * self.width + "┐",
        ]
        for row in grid:
            lines.append("│" + "".join(row) + "│")
        lines.append("└" + "─" * self.width + "┘")
        lines.append(f"Min: {lo:,} counts   (Ctrl+C to stop and save)")
        sys.stdout.write("\n".join(lines) + "\n")
        sys.stdout.flush()

    def close(self):
        pass

class Headband:
    def __init__(self, bus):
        self.bus = bus
        self.adapter = self.device = self.rx = self.tx = None
        self.scanning = self.own_connection = self.notifying = self.started = False
        self.ids = []
        self.packets = deque()
        self.dropped = False

    def call(self, path, interface, method, args=None, timeout=5000):
        return self.bus.call_sync('org.bluez', path, interface, method, args, None,
                                  Gio.DBusCallFlags.NONE, timeout, None)

    def objects(self):
        return self.call('/', 'org.freedesktop.DBus.ObjectManager',
                         'GetManagedObjects').unpack()[0]

    def locate(self, objects):
        for path, interfaces in objects.items():
            d = interfaces.get(DEVICE, {})
            if d.get('Address', '').upper() == ADDRESS and path.startswith(self.adapter + '/'):
                return path
        return None

    def stop_scan(self):
        if self.scanning:
            self.call(self.adapter, ADAPTER, 'StopDiscovery')
            self.scanning = False

    def connect(self):
        devices = self.objects()
        powered = sorted(p for p, interfaces in devices.items()
                         if interfaces.get(ADAPTER, {}).get('Powered'))
        if not powered:
            raise RuntimeError('Bluetooth is off. Try sudo rfkill unblock bluetooth.')
        self.adapter = powered[0]
        self.device = self.locate(devices)
        if not self.device or not devices[self.device][DEVICE].get('Connected'):
            print('Looking for', NAME, flush=True)
            self.call(self.adapter, ADAPTER, 'StartDiscovery')
            self.scanning = True
            deadline = time.monotonic() + 20
            while time.monotonic() < deadline:
                time.sleep(.55)
                devices = self.objects()
                self.device = self.locate(devices)
                if self.device:
                    break
            if not self.device:
                raise RuntimeError('Headband not found.')
            if not devices[self.device][DEVICE].get('Connected'):
                self.own_connection = True
                self.call(self.device, DEVICE, 'Connect', timeout=20000)
            self.stop_scan()
        deadline = time.monotonic()+12
        while True:
            devices = self.objects()
            d = devices.get(self.device, {}).get(DEVICE, {})
            if d.get('ServicesResolved') and d.get('Connected'):
                break
            if time.monotonic() > deadline:
                raise RuntimeError('Bluetooth services did not become ready.')
            time.sleep(.45)
        services = {p for p, ifaces in devices.items()
                    if p.startswith(self.device+'/') and ifaces.get(SVC, {}).get('UUID','').lower() == SERVICE}
        for path, ifaces in devices.items():
            c = ifaces.get(CHAR, {})
            if c.get('Service') not in services or not path.startswith(self.device+'/'):
                continue
            flags, uid = c.get('Flags', []), c.get('UUID','').lower()
            if uid == RX and 'notify' in flags:
                self.rx = path
            if uid == TX and 'write' in flags:
                self.tx = path
        if not self.rx or not self.tx:
            raise RuntimeError('Expected TH21A service missing.')
        for path, interface in [(self.rx, CHAR), (self.device, DEVICE)]:
            self.ids.append(self.bus.signal_subscribe('org.bluez', PROPS, 'PropertiesChanged',
                path, interface, Gio.DBusSignalFlags.NONE, self.changed, None))
        self.call(self.rx, CHAR, 'StartNotify')
        self.notifying = True

    def changed(self, bus, sender, path, interface, name, params, data=None):
        props = params.get_child_value(1)
        if path == self.device:
            connected = props.lookup_value('Connected', None)
            if connected is not None and not connected.get_boolean():
                self.dropped = True
        if path == self.rx:
            payload = props.lookup_value('Value', None)
            if payload is not None:
                self.packets.append(bytes(payload.get_data_as_bytes().get_data()))

    def command(self, key):
        args = GLib.Variant('(aya{sv})', (COMMANDS[key], {'type': GLib.Variant('s', 'request')}))
        self.call(self.tx, CHAR, 'WriteValue', args)

    def next_batch(self, cap):
        ctx = GLib.MainContext.default()
        for _ in range(30):
            if not ctx.pending():
                break
            ctx.iteration(False)
        if self.dropped:
            raise RuntimeError('Bluetooth disconnected.')
        while self.packets:
            try:
                yield decode(self.packets.popleft())
            except ValueError:
                cap.bad += 1

    def start(self, cap):
        self.command('info')
        deadline = time.monotonic()+5
        while time.monotonic() < deadline:
            for kind, model in self.next_batch(cap):
                if kind == 'info':
                    self.started = True
                    self.command('start')
                    return
            time.sleep(.012)
        raise RuntimeError('No TH21A model reply.')

    def close(self):
        def attempt(name, fn):
            try:
                fn()
            except Exception as e:
                pass
        if self.started and not self.dropped:
            attempt('end stream', lambda: self.command('stop'))
        if self.notifying and not self.dropped:
            attempt('end notifications', lambda: self.call(self.rx, CHAR, 'StopNotify'))
        for sid in self.ids:
            attempt('remove listener', lambda: self.bus.signal_unsubscribe(sid))
        if self.scanning:
            attempt('end scan', self.stop_scan)
        if self.own_connection and self.device and not self.dropped:
            attempt('disconnect', lambda: self.call(self.device, DEVICE, 'Disconnect'))

def run(bus, folder, seconds=30, terminal=False, ascii_view=False):
    band = Headband(bus)
    capture = Capture(folder)
    view = None
    elapsed = 0.0
    io_error = False
    try:
        band.connect()
        if ascii_view:
            view = TerminalOscillator(width=64, height=11)
        elif not terminal:
            try:
                # Desktop view omitted from this Lite build
                pass 
            except Exception as exc:
                print(f'Live chart unavailable ({exc}).', flush=True)
        band.start(capture)
        print(f'TH21A confirmed. Recording up to {seconds} s.', flush=True)
        start = last_packet = time.monotonic()
        next_text = next_frame = start
        while True:
            for kind, payload in band.next_batch(capture):
                if kind == 'samples':
                    capture.accept(payload)
                    last_packet = time.monotonic()
            now = time.monotonic()
            elapsed = now-start
            if view and view.stopped:
                break
            if now-last_packet > 5:
                raise RuntimeError('No packets received for five seconds.')
            if capture.total and now >= next_text:
                capture.file.flush()
                if not ascii_view:
                    print(f'{elapsed:5.1f}s   {capture.total:6d} samples   {capture.missing} missing   '
                          f'{capture.state()}   {capture.recent[-1][1]:,} counts', flush=True)
                next_text = now+1
            if view and now >= next_frame:
                try:
                    view.draw(capture, elapsed, seconds)
                except Exception as exc:
                    if not ascii_view:
                        print(f'Live chart stopped ({exc}).', flush=True)
                    view.close()
                    view = None
                next_frame = time.monotonic()+.20
            if elapsed >= seconds:
                if not capture.total:
                    raise RuntimeError('No sample packets received.')
                break
            time.sleep(.01)
    except OSError:
        io_error = True
        raise
    except KeyboardInterrupt:
        if ascii_view:
            print("\033[H\033[J") # Clear terminal again on exit
        print('\nStopped by keyboard.')
    finally:
        try:
            band.close()
        finally:
            capture.close()
            if view:
                view.close()
            if capture.path:
                print('Saved:', capture.path)
                print(capture.summary())
    return capture

def main():
    global Gio, GLib
    parser = argparse.ArgumentParser(description='Record TH21A packets locally for a bench test.')
    parser.add_argument('--seconds', type=int, default=30, help='capture duration (default 30)')
    parser.add_argument('--terminal', action='store_true', help='skip the live chart')
    parser.add_argument('--ascii', action='store_true', help='show live ASCII oscillator in terminal')
    args = parser.parse_args()
    try:
        from gi.repository import Gio, GLib
    except ImportError:
        sys.exit('Python GObject bindings missing. Use /usr/bin/python3 with python3-gi installed.')
    def interrupt(*unused):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupt)
    signal.signal(signal.SIGHUP, interrupt)
    try:
        run(Gio.bus_get_sync(Gio.BusType.SYSTEM, None), Path.home()/'EEG',
            args.seconds, args.terminal, args.ascii)
    except (RuntimeError, OSError, GLib.Error) as exc:
        sys.exit(f'Stopped: {exc}')

if __name__ == '__main__':
    main()
