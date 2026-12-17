#!/usr/bin/env python3
"""Read a GY-87 through the Linux character device /dev/gy87.

    python3 gy87io.py info
    python3 gy87io.py log samples.csv --minutes 1 --rate 100

info uses GY87_IOC_SAMPLE. Logging reads GY87_IOC_BATCH when available
and uses timed single reads if the driver was loaded without a FIFO.
For the text interface, run head -n 3 /dev/gy87.

The CSV columns use seconds, g, degrees per second, gauss, degrees C
and pascals. An empty field means that the channel is unavailable.
The output rate is rounded to an integer number of FIFO samples.
"""

import argparse
import ctypes
import errno
import math
import os
import struct
import sys
import time

try:
    import fcntl
except ImportError:
    fcntl = None


# ============================================================ raw log

LOG_HEADER = ('t,ax,ay,az,gx,gy,gz,mx,my,mz,temp,p,tbaro')


def _f(v, fmt):
    return '' if v is None else fmt % v


def log_line(s):
    m = s.mag if s.mag else (None, None, None)
    return ','.join([
        '%.4f' % s.t,
        '%.5f' % s.acc[0], '%.5f' % s.acc[1], '%.5f' % s.acc[2],
        '%.4f' % s.gyro[0], '%.4f' % s.gyro[1], '%.4f' % s.gyro[2],
        _f(m[0], '%.5f'), _f(m[1], '%.5f'), _f(m[2], '%.5f'),
        '%.3f' % s.temp, _f(s.p, '%.1f'), _f(s.tbaro, '%.2f')])


class RawSample(object):
    """Uncalibrated, chip frame.

    t      s, monotonic
    acc    g, as scaled by the chip's range setting
    gyro   deg/s
    mag    gauss, magnetometer's own axes (None if not present/fresh)
    temp   degC, IMU die temperature
    p      Pa (None until the barometer has a reading)
    tbaro  degC, barometer temperature (None likewise)
    """
    __slots__ = ('t', 'acc', 'gyro', 'mag', 'temp', 'p', 'tbaro', 'gap')

    def __init__(self, t, acc, gyro, mag, temp, p, tbaro, gap=False):
        self.t, self.acc, self.gyro, self.mag = t, acc, gyro, mag
        self.temp, self.p, self.tbaro = temp, p, tbaro
        self.gap = gap


class SampleClock(object):
    """Estimate FIFO time from the sample number. A second-order loop
    tracks the sensor period and smooths changes in the driver timestamps."""
    A = 1.0 / 512.0
    B = A * A / 4.0

    def __init__(self, period0=0.001):
        self.P = period0
        self.t = None
        self.seq = 0

    def __call__(self, t_drv, seq, gap):
        k = (seq - self.seq) & 0xFFFFFFFF
        if k >= 0x80000000:
            k -= 0x100000000
        if self.t is None or gap or k <= 0 or k > 100000:
            self.t, self.seq = t_drv, seq
            return t_drv
        tp = self.t + self.P * float(k)
        e = t_drv - tp
        self.t = tp + self.A * e
        self.P = self.P + self.B * e
        self.seq = seq
        return self.t


def _mean_sample(win):
    """One sample standing for several consecutive ones: means of time,
    acceleration, rotation rate and temperature; the newest magnetometer
    and barometer readings."""
    k = float(len(win))
    acc = tuple(sum(s.acc[i] for s in win) / k for i in range(3))
    gyro = tuple(sum(s.gyro[i] for s in win) / k for i in range(3))
    mag = next((s.mag for s in reversed(win) if s.mag is not None), None)
    last = win[-1]
    return RawSample(sum(s.t for s in win) / k, acc, gyro, mag,
                     sum(s.temp for s in win) / k, last.p, last.tbaro, win[0].gap)


def mpu_temp_c(raw, who):
    """Die temperature. A genuine MPU6050 and the 6500-family parts that
    clones are built on use different transfer functions."""
    if who == 0x68:
        return raw / 340.0 + 36.53
    return raw / 333.87 + 21.0


def paced(src, rate=100.0):
    """Use the FIFO or schedule individual ioctl calls on a monotonic clock."""
    if src.fifo:
        yield from src.stream(rate)
        return
    period = 1.0 / rate
    nxt = time.monotonic()
    while True:
        yield src.read()
        nxt += period
        slack = nxt - time.monotonic()
        if slack > 0:
            time.sleep(slack)
        else:
            nxt = time.monotonic()


def fifo_rate():
    """Read the selected rate, which may be lower than the requested rate."""
    try:
        with open('/sys/module/gy87/parameters/fifo_hz') as fh:
            return int(fh.read().strip())
    except (OSError, ValueError):
        return 0


class DriverSource(object):
    FMT = '<Q3i3ii3iiiIiiiIIII'
    SIZE = 88
    IOC = (2 << 30) | (SIZE << 16) | (ord('g') << 8) | 1
    # GY87_IOC_BATCH: every sample the IMU made since the last call, from
    # the driver's FIFO ring (driver loaded with fifo_hz > 0)
    BATCH_FMT = '<QIIII'
    IOC_BATCH = (3 << 30) | (24 << 16) | (ord('g') << 8) | 2
    BATCH_MAX = 64
    F_MAG, F_BARO, F_FIFO, F_GAP = 1, 2, 8, 16
    MAG_NAMES = {0: 'none', 1: 'HMC5883L', 2: 'QMC5883L', 3: 'QMC5883P'}

    def __init__(self, path='/dev/gy87'):
        assert struct.calcsize(self.FMT) == self.SIZE
        if fcntl is None:
            raise RuntimeError('the gy87 driver is only available on the board (Linux)')
        self.fd = os.open(path, os.O_RDONLY)
        try:
            self.buf = bytearray(self.SIZE)
            self.name = 'driver ' + path
            self.mag_name = '?'
            self.who = None
            self.lost = self.gaps = 0
            self.cbuf = ctypes.create_string_buffer(self.SIZE * self.BATCH_MAX)
            if struct.calcsize(self.BATCH_FMT) != 24:
                raise RuntimeError("invalid gy87_batch layout")
            self.fifo = self._probe_fifo()
            self.fifo_hz = fifo_rate() if self.fifo else 0
            self.clock = SampleClock(1.0 / (self.fifo_hz or 1000))
            if self.fifo:
                self.name += ' (FIFO %s Hz)' % (self.fifo_hz or '?')
        except BaseException:
            self.close()
            raise

    def _probe_fifo(self):
        """A zero-capacity request checks availability without consuming data."""
        try:
            self.read_batch(timeout_ms=0, max_samples=0)
            return True
        except OSError as exc:
            if exc.errno in (errno.ENODEV, errno.ENOTTY):
                return False
            raise

    def read_batch(self, timeout_ms=100, max_samples=None):
        """Read at most one batch, oldest record first."""
        mx = self.BATCH_MAX if max_samples is None else max_samples
        if not 0 <= mx <= self.BATCH_MAX or not 0 <= timeout_ms <= 1000:
            raise ValueError('invalid batch size or timeout')
        hdr = bytearray(struct.pack(self.BATCH_FMT, ctypes.addressof(self.cbuf),
                                    mx, 0, 0, timeout_ms))
        fcntl.ioctl(self.fd, self.IOC_BATCH, hdr, True)
        _, _, count, lost, _ = struct.unpack(self.BATCH_FMT, hdr)
        self.lost += lost
        raw = self.cbuf.raw[:count * self.SIZE]
        if count > mx:
            raise ValueError('invalid record count from driver')
        return [self._decode(raw[i * self.SIZE:(i + 1) * self.SIZE]) for i in range(count)]

    def _next_batch(self):
        """Bound the wait if a device stops delivering data."""
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            records = self.read_batch()
            if records:
                return records
        raise TimeoutError('no FIFO samples for two seconds')

    def stream(self, rate=100.0):
        """Average consecutive FIFO samples. Never average across a gap."""
        if not self.fifo:
            raise RuntimeError("FIFO disabled")

        hz = self.fifo_hz
        pending = []
        if not hz:
            # Keep the samples used to estimate the rate for the first window.
            self.clock = None
            while len(pending) < 50:
                pending.extend(self._next_batch())
            span = pending[-1].t - pending[0].t
            if span <= 0:
                raise ValueError('invalid FIFO timestamps')
            hz = max(1, round((len(pending) - 1) / span))
            self.clock = SampleClock(1.0 / hz)

        n = max(1, int(round(hz / rate)))
        if abs(hz - n * rate) > 0.01 * hz:
            print('FIFO %s Hz, averaging %d records per output (%.2f Hz)'
                  % (hz, n, hz / n), file=sys.stderr)

        win = []
        while True:
            pending = pending or self._next_batch()
            for s in pending:
                if s.gap:
                    win.clear()
                win.append(s)
                if len(win) == n:
                    yield _mean_sample(win) if n > 1 else win[0]
                    win.clear()
            pending = []

    def read(self):
        fcntl.ioctl(self.fd, self.IOC, self.buf, True)
        return self._decode(self.buf)

    def _decode(self, buf):
        (t_ns, ax, ay, az, gx, gy, gz, traw, mx, my, mz, p, tb, flags,
         alsb, glsb10, mlsb, mtype, _seq, who, _r) = \
            struct.unpack(self.FMT, buf)
        gap = bool(flags & self.F_GAP)
        t = t_ns / 1e9
        if flags & self.F_FIFO and self.clock is not None:
            t = self.clock(t, _seq, gap)
        if gap:
            self.gaps += 1
        self.mag_name = self.MAG_NAMES.get(mtype, '?')
        self.who = who
        gl = glsb10 / 10.0
        mag = None
        if flags & self.F_MAG and mlsb:
            mag = (mx / mlsb, my / mlsb, mz / mlsb)
        baro = bool(flags & self.F_BARO)
        return RawSample(t, (ax / alsb, ay / alsb, az / alsb),
                         (gx / gl, gy / gl, gz / gl), mag,
                         mpu_temp_c(traw, who),
                         float(p) if baro else None,
                         tb / 10.0 if baro else None, gap)

    def close(self):
        os.close(self.fd)


def cmd_info(src, args):
    s = src.read()
    for _ in range(30):
        s = src.read()
        time.sleep(0.01)
    print('source       : %s' % src.name)
    print('IMU          : WHO_AM_I 0x%02x%s' % (
        src.who or 0, '' if src.who == 0x68 else '  (not a genuine MPU6050)'))
    print('magnetometer : %s' % src.mag_name)
    print('accel        : %+.3f %+.3f %+.3f g   |a| %.3f'
          % (s.acc + (math.sqrt(sum(v * v for v in s.acc)),)))
    print('gyro         : %+.2f %+.2f %+.2f dps' % s.gyro)
    if s.mag:
        print('mag          : %+.3f %+.3f %+.3f G   |m| %.3f'
              % (s.mag + (math.sqrt(sum(v * v for v in s.mag)),)))
    print('IMU temp     : %.2f C' % s.temp)
    print('pressure     : %s' % ('%.0f Pa, %.1f C' % (s.p, s.tbaro)
                                 if s.p else 'not yet'))


def cmd_log(src, args):
    n = 0
    t_end = time.monotonic() + args.minutes * 60.0 if args.minutes else None
    with open(args.path, 'w') as fh:
        fh.write(LOG_HEADER + '\n')
        print('logging to %s at %.0f Hz - Ctrl+C to stop' % (args.path,
                                                             args.rate))
        try:
            for s in paced(src, args.rate):
                fh.write(log_line(s) + '\n')
                n += 1
                if n % max(1, int(args.rate * 5)) == 0:
                    fh.flush()
                    sys.stdout.write('\r  %d samples, %.1f C   ' % (n, s.temp))
                    sys.stdout.flush()
                if t_end and time.monotonic() > t_end:
                    break
        except KeyboardInterrupt:
            pass
    print('\n%d samples written' % n)
    if src.fifo:
        print('lost: %d, gaps: %d' % (src.lost, src.gaps))


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    cmds = ap.add_subparsers(dest='cmd')
    info = cmds.add_parser('info', help='show the current sensor readings')
    info.set_defaults(run=cmd_info)
    log = cmds.add_parser('log', help='log sensor readings to CSV')
    log.add_argument('path', help='output CSV file')
    log.add_argument('--rate', type=float, default=100.0, help='target Hz (default 100)')
    log.add_argument('--minutes', type=float, default=0.0, help='duration, 0 until Ctrl+C')
    log.set_defaults(run=cmd_log)
    args = ap.parse_args()
    if not args.cmd:
        ap.error('choose info or log')
    if args.cmd == 'log':
        if not 0 < args.rate <= 1000:
            ap.error('rate must be positive and at most 1000 Hz')
        if not math.isfinite(args.minutes) or args.minutes < 0:
            ap.error('minutes must be finite and nonnegative')
    try:
        src = DriverSource()
        try:
            args.run(src, args)
        finally:
            src.close()
    except (OSError, RuntimeError, ValueError) as exc:
        ap.exit(1, 'gy87io: %s\n' % exc)


if __name__ == '__main__':
    main()
