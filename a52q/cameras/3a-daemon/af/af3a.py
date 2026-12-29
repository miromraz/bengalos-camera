"""Stock AF + PDLib sessions for the 3A daemon (original ARM32 libraries).

One harness process runs com.wrapper.stats.af.so + com.qti.stats.af.so
("tuning-af-stream"), a second com.qti.stats.pdlib.so ("tuning-pdlib").
Per request, in the stock order: PDLib Early (partial frame) -> AF -> PDLib
Normal (full frame), on every request: stock's skipFactor is 1 and its log has
both calls for each of the 21 requests of capture main-af. Protocol: N4-AF.md.
"""
import glob
import os
from pathlib import Path
import re
import struct
import subprocess

import bf as bafcfg
import faces
from eeprom import af_words
from lens import dac, table

NROI = 25
BF_BYTES = NROI * (4 * 8 + 2 * 4)    # h1_sum, v_sum, h1_sharp, v_sharp; h1_n, v_n
PD_BYTES = 3264512                  # 472x3456 PLAIN16_10 (stride 944) + 2048 tail
# magic, sequence, flags(1 BF, 2 PD, 4 with 2: it is in the shared pd_file(), not behind the request;
# 0x100: bits 4..6 AFFocusMode, 12..14 AFControlCommand, 7 = none),
# current lens position, lux, exposure index, gain, fps, bv,
# exposure_ns, early gain/fps/lines, normal gain/fps
REQUEST = struct.Struct('<4s3IfIfIfQfIIfI')
# magic, status, sequence, position, code, defocus, confidence, phase, focus done, AFAlgoStatusType,
# 25 x (left, top, width, height), 12 BF registers (bf.py)
REPLY = struct.Struct('<4s4IiIfIi100H12I')
REC = struct.Struct('<IIfIffiffQiIf')                  # AFRec head, then the BF arrays
VIEW = struct.Struct('<9I')         # AFView: crop window, touch region and its weight (0: none)
WINDOW = struct.Struct('<I4fII')    # PDLib window: type, start x/y, end x/y, count h/v


def pd_file(config):
    """A new PD buffer, which the client writes and PDLib's process maps."""
    path = Path(config['pd_dir'])/'pd.raw'
    path.unlink(missing_ok=True)
    fd = os.open(path, os.O_RDWR | os.O_CREAT | os.O_EXCL, 0o600)
    os.truncate(fd, PD_BYTES)
    return fd


class StockAF:
    faces = None        # the last result of the face detection

    def __init__(self, config, pd_fd):
        self.pd_fd = pd_fd
        self.dir = Path(config['pd_dir'])
        self.guest = config.get('pd_dir_guest', config['pd_dir'])
        fifo = self.dir / 'frames.txt'
        fifo.unlink(missing_ok=True)
        os.mkfifo(fifo, 0o644)
        # O_RDWR never blocks, so a harness that died is seen as EOF, not a hang
        self.frames = os.fdopen(os.open(fifo, os.O_RDWR), 'w')
        # Always use the calibration from the current module.
        path, = glob.glob(config['af_eeprom'])
        mid, mac, far = af_words(Path(path).read_bytes())
        env, self.table = dict(os.environ, AF_CAL=f'{mid}:{mac}:{far}'), table(mac, far)
        if selectors := config.get('selectors'):
            env = dict(env or os.environ, AF_SELECTORS=':'.join(map(str, selectors)))
        if size := config.get('size'):       # of the sensor's picture, else 4624x3468
            env = dict(env or os.environ, AF_SIZE='%d:%d' % tuple(size))
        self.af = self._spawn(config['af_command'], env)
        self.pd = self._spawn(config['pd_command'] + [self.guest], env)
        self.window = None          # AF's PDAF window from the previous request
        self.view = None            # a new crop window and touch region for the next request

    @staticmethod
    def _spawn(command, env):
        return subprocess.Popen(command, env=env, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)

    def close(self):
        # closing the frame list ends PDLib's loop: Destroy stores its adaptive data
        self.frames.close()
        for p in (self.af, self.pd):
            p.stdin.close()
            try:
                p.communicate(timeout=30)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()

    __enter__ = lambda self: self

    def __exit__(self, *_):
        self.close()

    @staticmethod
    def _until(process, pattern):
        while line := process.stdout.readline():
            if m := re.match(pattern, line.decode(errors='replace')):
                return m
        raise RuntimeError(f'harness exited ({process.poll()})')

    def pdlib(self, sequence, trigger, gain, exposure_ns, fps, lines, lens):
        """One PDLib Process call on DIR/pd.raw -> (defocus, confidence, phase)."""
        if self.window:
            w = self.window
            roi = f' {w[1]:.9g} {w[2]:.9g} {w[3]:.9g} {w[4]:.9g} {w[5]} {w[6]} {trigger} 0'
        else:                        # AF's default window, as the harness holds it
            roi = ' 0.400086313 0.400230944 0.599913418 0.600057745 1 1 %d 0' % trigger
        self.frames.write(f'{sequence} pd.raw {gain:.6f} {exposure_ns} {fps} {lines} {lens}{roi}\n')
        self.frames.flush()
        m = self._until(self.pd, rf'PDLib Window request {sequence} trigger={trigger} index=0 '
                                 r'defocus=(-?\d+) confidence=(\d+) phase=(\S+)')
        return int(m[1]), int(m[2]), float(m[3])

    def process(self, head, bf, pd_buffer):
        (_, sequence, flags, lens, lux, expidx, gain, fps, bv, exposure_ns,
         early_gain, early_fps, early_lines, normal_gain, normal_fps) = head
        defocus, confidence, phase = 0, 0, 0.0
        if self.faces is not None:
            flags |= 0x200
        if flags & 2:
            if not flags & 4:
                os.pwrite(self.pd_fd, pd_buffer, 0)
            # Stock runs Early when the rows of the PD window have arrived (2082 or 2258 of
            # 3468). A client with only the whole frame says 3468, which PDLib answers like
            # Normal, so cut it to the window. 0.600058: the harness's default window end.
            if early_lines >= 3468:
                early_lines = min(int((self.window[4] if self.window else 0.600058) * 3468) + 4, 3468)
            defocus, confidence, phase = self.pdlib(sequence, 0, early_gain, exposure_ns, early_fps,
                                                    early_lines, lens)
        view, self.view = VIEW.pack(*self.view) if self.view else b'', None
        self.af.stdin.write(REC.pack(sequence, 4 | flags & ~8 | (8 if view else 0), lux, expidx, 0.0, gain, fps, 100.0,
                                     bv, exposure_ns, defocus, confidence, phase) + bf + view)
        if self.faces is not None:
            self.af.stdin.write(faces.af(self.faces))
        self.af.stdin.flush()
        m = self._until(self.af, rf'AFR request={sequence} rc=(\d+) written=\d+ type=\d+ lens=(\d+) '
                                 r'dac=\d+ status=\d+ window=([0-9a-f]{56}) done=(\d+) state=(-?\d+) baf=(\S+)')
        position = int(m[2])
        window = WINDOW.unpack(bytes.fromhex(m[3]))
        if window[5]:
            self.window = window
        if flags & 2:                # history only; AF consumed the Early result
            self.pdlib(sequence, 1, normal_gain, exposure_ns, normal_fps, 3468, position)
        windows, registers = bafcfg.parse(m[6])
        return (b'A3S1', int(m[1]), sequence, position, dac(position, self.table), defocus, confidence, phase,
                int(m[4]), int(m[5]), *windows, *registers)
