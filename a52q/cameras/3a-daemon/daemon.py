#!/usr/bin/env python3
"""Socket front end for the ORIGINAL stock AEC/AWB libraries (harness3a).

All algorithm work is Stock3aObserver from tools/ (unchanged): this file adds
only the socket, the requests of frames without statistics, the start values
and the sensor mapping. One client at a time; every connection is a new stock
3A session. The socket a client comes in by selects the tuning. Protocol: README.md.
"""
import argparse
import contextlib
import hashlib
import json
import os
from pathlib import Path
import select
import signal
import socket
import struct
import sys
import time

sys.path.insert(0, os.environ.get('A52Q_TOOLS') or str(Path(__file__).resolve().parents[2]/'tools'))
from camss_stock_3a import Stock3aObserver, encode_statistics  # noqa: E402
from camss_stock_aec import record  # noqa: E402
from camss_stock_profiles import PROFILES  # noqa: E402
sys.path.insert(1, str(Path(__file__).resolve().parent/'af'))
import af3a  # noqa: E402
import faces  # noqa: E402

QCIS_SIZE = 302216
HELLO = struct.Struct('<4sII')                  # magic, status, pipeline_delay; a REPLY with the start values follows
REQUEST = struct.Struct('<4sIQIII')             # magic, sequence, timestamp_us, exposure_lines, analogue_code, length
LIMITS = struct.Struct('<4s2f')                 # magic, lowest and highest frame rate from the next request on; no reply
REPLY = struct.Struct('<4s7IQ6fI2fIf')           # see README.md
# What the user set, from the next request on; no reply. magic, exposure compensation in EV, lock, touch region
# (left, top, width, height in parts of the sensor image, all 0: none). Stock's exposure does not follow the zoom.
CONTROLS = struct.Struct('<4sfI4f')
VIEW = struct.Struct('<4s4I5I')                 # AF: magic, crop window, touch region and weight in sensor pixels
SENSOR = (4624, 3468)                           # else the config's "size"
EV_STEPS = 10                                   # AE compensation index per EV (measured: sim/sim_controls.py)


def inside(area, size):
    x, y, w, h = area
    return x >= 0 and y >= 0 and w >= 0 and h >= 0 and x + w <= size[0] and y + h <= size[1]


class Observer(Stock3aObserver):
    faces = None        # the last result of the face detection
    fps = None
    controls = b''              # AEC parameters the user set: stock gives them with every request

    def set_controls(self, ev, lock, touch):
        if not -4 <= ev <= 4 or not inside(touch, (1.00001, 1.00001)):
            raise ValueError('bad controls')
        self.controls = (record(1, 3, struct.pack('<i', round(ev * EV_STEPS))) + record(1, 6, struct.pack('<I', bool(lock)))
                         + record(1, 9, struct.pack('<5f', *touch, 1.0) if touch[2] else b''))

    def _metadata(self, request):
        """A variant's tuning selectors and frame rates (min, max) replace those of the base class."""
        out = b''
        if self.faces is not None:
            out += record(1, 29, faces.aec(self.faces, self.profile.size))
            self.awb.faces = faces.awb(self.faces, request, self.profile)
        if request == 1 and 'selectors' in self.config:
            out += record(4, 0, b''.join(struct.pack('<2I', *m) for m in enumerate([0, *self.config['selectors']])))
        if request == 1 and 'fps' in self.config:
            out += record(1, 7, struct.pack('<2f', *reversed(self.config['fps'])))
        elif self.fps:              # as stock's app changes its frame rate range in a running session
            out += record(1, 7, struct.pack('<2f', *reversed(self.fps)))
            self.fps = None
        return out + super()._metadata(request) + self.controls

    def skip(self, sequence):
        """Requests of the frames before `sequence` that had no statistics.

        Stock AEC looks up the exposure of a frame in its own request history,
        so requests must follow the sensor's frames. As at startup, it gets a
        request without statistics. After a longer gap only the requests the
        next statistics can refer to matter.
        """
        for missing in range(max(self.previous_sequence + 1, sequence - self.delay - 2), sequence):
            request = missing + self.delay + 1
            self.previous_aec = self.aec.update(
                request, self._metadata(request) + encode_statistics(None, request))
        self.previous_sequence = sequence - 1


def reply(aec, awb, sequence, apply, profile=PROFILES['s5kgw1p-4624x3468-stock-v1']):
    c = profile.controls(aec)
    short, long = aec['exposures'][0], aec['exposures'][1]
    return (b'A3R1', 0, sequence, apply,
            c['frame_lines'], c['exposure_lines'], c['analogue_gain_code'], c['digital_gain_code'],
            aec['exposure_ns'], aec['total_gain'], c['isp_gain'], aec.get('predictive_gain', 1.0),
            *awb['rgb'], awb['cct'], aec['lux'], long['sensitivity'] / short['sensitivity'], aec['settled'],
            aec['exposures'][2]['gain'])                # SAFE: what stock's noise blocks take


BRIGHT = struct.Struct('<3I')                   # follows a REPLY that was asked for with A3Q2


def bright(aec):
    """What Samsung's wrapper decides Auto HDR by, None with an older harness."""
    if 'bright_cells' in aec:
        return aec['bright_cells'], aec['bright_average'], aec['brightness_settled']


def start(observer):
    """What stock starts the sensor with: its requests before any statistics. The sequence says if A3Q2 is known."""
    return reply(observer.previous_aec, observer.previous_awb, int(bright(observer.previous_aec) is not None), 0, observer.profile)


def decide(observer, sequence, timestamp_us, payload):
    observer.skip(sequence)
    r = observer.observe(dict(sequence=sequence, sha256=hashlib.sha256(payload).hexdigest(),
                              timestamp_us=timestamp_us, _qcis=payload))
    return reply(r['aec'], r['awb'], sequence, sequence + observer.delay, observer.profile)


def state_file():
    directory = os.environ.get('STATE_DIRECTORY')       # systemd StateDirectory=
    return directory and Path(directory)/'start.json'


def load_state(config):
    """Stock starts from the exposure and white balance the last session ended with."""
    try:
        state = json.loads(state_file().read_text())
        return dict(config, aec_startup_sensitivity=state['aec'], awb_startup=state['awb'])
    except (AttributeError, KeyError, OSError, TypeError, ValueError):
        return config


def save_state(observer):
    path = state_file()
    if not path or observer.previous_sequence < 0:
        return
    path.with_suffix('.new').write_text(json.dumps(dict(
        aec=[e['sensitivity'] for e in observer.previous_aec['exposures']],
        awb=dict(rgb=observer.previous_awb['rgb'], cct=observer.previous_awb['cct']))))
    path.with_suffix('.new').replace(path)


def read(stream, size):
    data = stream.read(size)
    if len(data) != size:
        raise EOFError
    return data


def variant(config, path):
    """The config of the socket NAME[-CAMERA][-VARIANT].sock: with what 'cameras' and 'variants' have for them."""
    camera, _, name = Path(path).stem.partition('-')[2].partition('-')
    other = config.get('cameras', {}).get(camera)
    if other is None:
        return dict(config, **config.get('variants', {}).get(f'{camera}-{name}'.strip('-'), {}))
    config = dict(config, **other, **config.get('variants', {}).get(name, {}))
    if 'awb_unit' in other:
        config['awb_command'] = config['awb_command'][:-1] + [other['awb_unit']]
    return config


def serve(connection, config, over=lambda: None):
    # AEC/AWB and AF are each optional; AF starts on the first AF request.
    def observe():
        try:
            return Observer(load_state(config), retain_observations=False)
        except ValueError as error:             # a state file stock would refuse
            print(f'start values: {error}', file=sys.stderr, flush=True)
            return Observer(config, retain_observations=False)
    with connection, connection.makefile('rb') as stream, \
            observe() if 'aec_command' in config else contextlib.nullcontext() as observer, \
            contextlib.ExitStack() as exits:
        af = detected = None
        first = start(observer) if observer else (b'A3R1', *[0] * 19)
        hello = HELLO.pack(b'A3H3', 0, observer.delay if observer else 0) + REPLY.pack(*first)
        # The PD buffer goes along with the hello: 3 MB a frame through the socket stall both ends.
        pd_file = af3a.pd_file(config) if 'af_command' in config else None
        socket.send_fds(connection, [hello], [pd_file] if pd_file else [])
        commanded = {i: first[5:7] for i in range(observer.delay)} if observer else {}
        times, missed, mismatches = [], 0, 0
        try:
            while True:
                head = read(stream, 4)
                if head == faces.MAGIC:
                    detected = read(stream, faces.SIZE)
                    faces.parse(detected)
                    if observer:
                        observer.faces = detected
                    continue
                if head == b'A3F1' and 'af_command' in config:
                    head = af3a.REQUEST.unpack(head + read(stream, af3a.REQUEST.size - 4))
                    bf = read(stream, af3a.BF_BYTES)
                    pd = read(stream, af3a.PD_BYTES) if head[2] & 6 == 2 else b''
                    began = time.monotonic()
                    af = af or exits.enter_context(af3a.StockAF(config, pd_file))
                    af.faces = detected
                    connection.sendall(af3a.REPLY.pack(*af.process(head, bf, pd)))
                    times.append(time.monotonic() - began)
                    continue
                if head == b'A3L1' and observer:
                    fps = LIMITS.unpack(head + read(stream, LIMITS.size - 4))[1:]
                    if not 1 <= fps[0] <= fps[1] <= 240:
                        raise ValueError('bad frame rate limits')
                    observer.fps = fps
                    continue
                if head == b'A3C1' and observer:
                    _, ev, lock, *touch = CONTROLS.unpack(head + read(stream, CONTROLS.size - 4))
                    observer.set_controls(ev, lock, touch)
                    continue
                if head == b'A3C2' and 'af_command' in config:
                    view = VIEW.unpack(head + read(stream, VIEW.size - 4))[1:]
                    size = config.get('size', SENSOR)
                    if not inside(view[:4], size) or not inside(view[4:8], size):
                        raise ValueError('bad AF view')
                    af = af or exits.enter_context(af3a.StockAF(config, pd_file))
                    af.view = view
                    continue
                magic, sequence, timestamp, lines, analogue, length = REQUEST.unpack(
                    head + read(stream, REQUEST.size - 4))
                extended = magic == b'A3Q2' and first[2]
                if magic != b'A3Q1' and not extended or length != QCIS_SIZE or not observer:
                    raise ValueError('bad request header')
                payload = read(stream, length)
                began = time.monotonic()
                missed += sequence - observer.previous_sequence - 1
                # The stock algorithm has no applied-exposure input in this
                # transport; the client's values are only checked and reported.
                expected = commanded.pop(sequence, None)
                if expected and lines and expected != (lines, analogue):
                    mismatches += 1
                    if mismatches in (1, 10, 100):
                        print(f'frame {sequence}: applied {lines}/{analogue}, commanded {expected} '
                              f'({mismatches} mismatches)', file=sys.stderr, flush=True)
                answer = decide(observer, sequence, timestamp, payload)
                if extended:
                    connection.sendall(REPLY.pack(b'A3R2', *answer[1:]) + BRIGHT.pack(*bright(observer.previous_aec)))
                else:
                    connection.sendall(REPLY.pack(*answer))
                times.append(time.monotonic() - began)
                commanded = {k: v for k, v in commanded.items() if k > sequence}
                commanded[answer[3]] = answer[5:7]
        finally:
            if observer:
                save_state(observer)
                over()      # AF: only once its harness has stored its data and exited
            if times:
                times.sort()
                print(f'{len(times)} decisions, ms median {times[len(times)//2]*1e3:.1f} '
                      f'p95 {times[len(times)*95//100]*1e3:.1f} max {times[-1]*1e3:.1f}; '
                      f'{missed} frames without statistics, {mismatches} exposure mismatches',
                      file=sys.stderr, flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--config', type=Path, required=True)
    ap.add_argument('--socket', default='/run/a52q-3a/3a.sock')
    a = ap.parse_args()
    config = json.loads(a.config.read_text())
    encoder = os.environ.get('CAMSS_STOCK_QCIS_LIB')
    if encoder and not os.path.exists(encoder):
        print(f'{encoder} is missing: the Python encoder takes 20 ms more per frame', file=sys.stderr, flush=True)
        del os.environ['CAMSS_STOCK_QCIS_LIB']
    if os.environ.get('LISTEN_FDS'):            # systemd socket activation
        servers = [socket.socket(fileno=3 + i) for i in range(int(os.environ['LISTEN_FDS']))]
    else:
        server = socket.socket(socket.AF_UNIX)
        Path(a.socket).unlink(missing_ok=True)
        server.bind(a.socket)
        os.chmod(a.socket, 0o660)
        server.listen(1)
        servers = [server]
    # This process only accepts; each session runs in a child. The stock
    # session teardown ignores SIGTERM for its duration, which would lose a
    # stop sent to this process. A handler, not the default action: as PID 1
    # (PrivatePIDs=) a default SIGTERM is discarded.
    signal.signal(signal.SIGTERM, lambda *_: os._exit(0))
    # A child holds `running` until its session is over: the next one waits for
    # its state, not for the seconds its algorithm processes may take to exit.
    signal.signal(signal.SIGCHLD, signal.SIG_IGN)
    while True:
        server = select.select(servers, [], [])[0][0]
        connection, _ = server.accept()
        ended, running = os.pipe()
        child = os.fork()
        if not child:
            signal.signal(signal.SIGCHLD, signal.SIG_DFL)
            status = 1
            try:
                chosen = variant(config, server.getsockname())
                os.environ.update(chosen.get('environment', {}))
                for s in servers:
                    s.close()
                serve(connection, chosen, lambda: os.close(running))
            except EOFError:
                status = 0
            except Exception as error:  # the session is gone; the client falls back
                print(f'session failed: {type(error).__name__}: {error}', file=sys.stderr, flush=True)
            finally:
                os._exit(status)
        connection.close()
        os.close(running)
        os.read(ended, 1)
        os.close(ended)


if __name__ == '__main__':
    main()
