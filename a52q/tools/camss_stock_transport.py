"""Bounded subprocess transport shared by the original AEC and AWB clients."""
import math
import os
import select
import signal
import subprocess
import threading
import time
from collections import deque
from camss_stock_diagnostics import emit
from camss_sensor_writer import defer_cleanup_signals


class _DefaultStop(BaseException):
    """A recorded fatal default stop that must wait for child cleanup."""


class _ProcessAcquisition:
    """Defer Python stop handlers until Popen's result has an owned reference.

    Block only handler transitions, never the actual spawn: a child must not
    inherit a newly blocked stop-signal mask. Python handlers only run in the
    main thread; constructors in other threads need no handler substitution.
    """
    signals = {signal.SIGINT, signal.SIGTERM, signal.SIGHUP, signal.SIGALRM}

    def __init__(self, owner):
        self.owner, self.pending = owner, None
        self.owned = False
        self.enabled = threading.current_thread() is threading.main_thread()

    def _record(self, signum, frame):
        if self.pending is None:
            self.pending = signum, frame
            if self.owned:
                self._deliver()

    def acquired(self):
        self.owned = True
        if self.pending is not None:
            self._deliver()

    def _deliver(self):
        signum, frame = self.pending
        handler = self.handlers[signum]
        if handler == signal.SIG_DFL:
            raise _DefaultStop()
        handler(signum, frame)
        # A non-raising handler did not cancel construction; later signals
        # should continue to invoke it according to the original semantics.
        self.pending = None

    def __enter__(self):
        if not self.enabled:
            return self
        mask = signal.pthread_sigmask(signal.SIG_BLOCK, self.signals)
        self.handlers = {sig: signal.getsignal(sig) for sig in self.signals}
        try:
            for sig, handler in self.handlers.items():
                if handler != signal.SIG_IGN:
                    signal.signal(sig, self._record)
        except BaseException:
            for sig, handler in self.handlers.items():
                signal.signal(sig, handler)
            raise
        finally:
            signal.pthread_sigmask(signal.SIG_SETMASK, mask)
        return self

    def __exit__(self, kind, error, traceback):
        if not self.enabled:
            return False
        mask = signal.pthread_sigmask(signal.SIG_BLOCK, self.signals)
        pending = self.pending
        default = pending is not None and self.handlers[pending[0]] == signal.SIG_DFL
        try:
            if default:
                # Delivering a fatal default first would bypass Python cleanup.
                # The complete owned child must be reaped before that delivery.
                if self.owner.process is not None and self.owner.process.poll() is None:
                    self.owner.close()
        finally:
            for sig, handler in self.handlers.items():
                signal.signal(sig, handler)
            signal.pthread_sigmask(signal.SIG_SETMASK, mask)
        if default:
            signal.raise_signal(pending[0])
        return False


class StockAlgorithmSession:
    def __init__(self, command, label, ready, timeout=10):
        self.label = label
        if (not isinstance(command, list) or not command or
                any(not isinstance(arg, str) or not arg for arg in command)):
            raise ValueError(f'stock {self.label} command must be a nonempty argv list')
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError(f'invalid stock {self.label} timeout')
        self.timeout = timeout
        self.diagnostics = deque(maxlen=64)
        self.buffer = b''
        self.process = None
        cleaned_error = None
        try:
            with _ProcessAcquisition(self) as acquisition:
                try:
                    self.process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                                    stderr=subprocess.STDOUT, bufsize=0)
                    acquisition.acquired()
                    os.set_blocking(self.process.stdin.fileno(), False)
                    os.set_blocking(self.process.stdout.fileno(), False)
                    self._exchange(b'', lambda line: line.startswith(ready))
                except BaseException as error:
                    cleaned_error = error
                    self._close_after_error(error)
                    raise
        except BaseException as error:
            # Handler restoration can itself deliver a newly pending Python
            # cancellation. The owned process remains protected on that edge.
            if cleaned_error is not error:
                self._close_after_error(error)
            raise

    def _close_after_error(self, error):
        try:
            self.close()
        except BaseException as cleanup:
            self.cleanup_failure = repr(cleanup)
            process = self.process
            live = process is not None and process.poll() is None
            detail = f'cleanup failed: {cleanup!r}; child_pid={getattr(process, "pid", None)} live={live}'
            if hasattr(error, 'add_note'):
                error.add_note(detail)
            emit('algorithm-cleanup-failed', label=self.label, detail=detail)

    def _exchange(self, payload, accept):
        deadline, sent = time.monotonic()+self.timeout, 0
        while True:
            while b'\n' in self.buffer:
                raw, self.buffer = self.buffer.split(b'\n', 1)
                line = raw.decode(errors='replace')
                self.diagnostics.append(line)
                if line.startswith('AWB channel parser errors frame=') and not line.endswith(': 0'):
                    raise RuntimeError(f'stock {self.label} failed to consume statistics')
                if accept(line):
                    if sent != len(payload):
                        raise RuntimeError(f'stock {self.label} replied before full input')
                    return line
            remaining = deadline-time.monotonic()
            if remaining <= 0:
                emit('algorithm-timeout',label=self.label,detail='\n'.join(self.diagnostics)[-512:],sent=sent,payload_bytes=len(payload))
                raise TimeoutError(f'stock {self.label} response timed out')
            readable, writable, _ = select.select([self.process.stdout],
                [self.process.stdin] if sent < len(payload) else [], [], remaining)
            if writable:
                sent += os.write(self.process.stdin.fileno(), payload[sent:])
            if readable:
                data = os.read(self.process.stdout.fileno(), 65536)
                if not data:
                    # stderr shares this already-drained pipe. Retain its
                    # bounded tail without another read/wait on the error path.
                    tail = '\n'.join(line[-1024:] for line in self.diagnostics)
                    if self.buffer:
                        tail += '\n' + self.buffer[-1024:].decode(errors='replace')
                    tail = tail[-4096:].strip()
                    detail = f'; diagnostic tail:\n{tail}' if tail else ''
                    emit('algorithm-eof',label=self.label,detail=tail[-512:],sent=sent,payload_bytes=len(payload))
                    raise RuntimeError(f'stock {self.label} closed its output{detail}')
                self.buffer += data
                if len(self.buffer) > 1024*1024:
                    raise RuntimeError(f'stock {self.label} response line too long')

    def close(self):
        process = getattr(self, 'process', None)
        if process is None:
            return
        # First and repeated stop signals cannot abandon an acquired native
        # owner. Preserve output until actual exit, including timeout/kill paths.
        with defer_cleanup_signals():
            first = None
            if process.stdin is not None and not process.stdin.closed:
                try:
                    process.stdin.close()
                except OSError as error:
                    first = error
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=3)
            if process.stdout is not None and not process.stdout.closed:
                process.stdout.close()
            if first is not None:
                raise first

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

