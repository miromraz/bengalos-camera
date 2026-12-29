"""Single-owner sensor writes outside the capture interpreter's GIL.

One bounded command is admitted at a time. The child checks the exact original
SOF deadline before touching I2C and verifies group release/readback afterward.
It is spawned/warmed before streaming, and opens the sensor after STREAMON.
"""
import copy
import contextlib
import multiprocessing
import signal
import threading
import time


@contextlib.contextmanager
def defer_cleanup_signals():
    """A repeated stop must not abandon a sensor/DMA owner during rollback.

    Ignore stop signals in the main interpreter while callbacks drain. Child
    owners are never terminated; their pending write and exit remain barriers.
    Other threads cannot install Python handlers and use the caller's barrier.
    """
    if threading.current_thread() is not threading.main_thread():
        yield
        return
    signals = {signal.SIGINT, signal.SIGTERM, signal.SIGHUP, signal.SIGALRM}
    previous_mask = signal.pthread_sigmask(signal.SIG_BLOCK, signals)
    handlers = {sig: signal.getsignal(sig) for sig in signals}
    try:
        for sig in signals:
            signal.signal(sig, signal.SIG_IGN)
        signal.pthread_sigmask(signal.SIG_SETMASK, previous_mask)
        yield
    finally:
        signal.pthread_sigmask(signal.SIG_BLOCK, signals)
        for sig, handler in handlers.items():
            signal.signal(sig, handler)
        signal.pthread_sigmask(signal.SIG_SETMASK, previous_mask)


def _writer_main(commands, results, budget_ns, factory):
    transport = None
    try:
        if factory is None:
            from camss_stock_sensor import StockSensorTransport
            factory = StockSensorTransport
        results.send(('ready', None))
        while (message := commands.recv()) is not None:
            kind, payload = message
            if kind == 'open':
                transport = factory()
                results.send(('opened', None))
                continue
            entry, aec, mode = payload
            try:
                if kind != 'write' or transport is None:
                    raise RuntimeError('sensor writer is not active')
                entry['bus_checked_ns'] = time.monotonic_ns()
                if entry['bus_checked_ns']+budget_ns > entry['deadline_ns']:
                    raise TimeoutError('sensor process missed grouped-write start deadline')
                applied = transport.apply(aec, ae_mode=mode)
                entry.update(action='written', transfer=applied)
                if not entry['sof_timestamp_ns'] <= applied['write_start_ns'] < applied['write_end_ns'] < entry['deadline_ns']:
                    raise TimeoutError('group hold release exceeded measured write window')
                results.send(('written', entry))
            except BaseException as error:
                entry.update(reason=repr(error))
                results.send(('failed', (type(error).__name__, str(error), entry)))
    except BaseException as error:
        try:
            results.send(('fatal', (type(error).__name__, str(error))))
        except (BrokenPipeError, OSError):
            pass
    finally:
        if transport is not None:
            transport.close()
        commands.close()
        results.close()


class SensorWrite:
    def __init__(self, owner):
        self.owner = owner
        self.value = self.error = None
        self.finished = False

    def done(self):
        return self.finished or self.owner.results.poll()

    def result(self):
        if not self.finished:
            kind, payload = self.owner.results.recv()
            self.finished = True
            self.owner.pending = None
            if kind == 'written':
                self.value = payload
            else:
                if kind == 'failed':
                    name, text, entry = payload
                    self.owner.failure = entry
                else:
                    name, text = payload
                self.error = (TimeoutError if name == 'TimeoutError' else RuntimeError)(text)
        if self.error is not None:
            raise self.error
        return self.value


class SensorWriter:
    def __init__(self, budget_ns, factory=None):
        context = multiprocessing.get_context('spawn')
        commands, self.commands = context.Pipe(False)
        self.results, results = context.Pipe(False)
        self.process = context.Process(target=_writer_main, args=(commands, results, budget_ns, factory))
        self.pending = self.failure = None
        self.closed = self.active = False
        self.process.start()
        commands.close()
        results.close()
        try:
            if not self.results.poll(20) or self.results.recv() != ('ready', None):
                raise RuntimeError('sensor writer did not warm up')
        except BaseException:
            self.close()
            raise

    @property
    def result_fd(self):
        return self.results.fileno()

    def activate(self):
        if self.active or self.closed:
            raise RuntimeError('sensor writer already active or closed')
        self.commands.send(('open', None))
        message = self.results.recv()
        if message != ('opened', None):
            raise RuntimeError(f'sensor writer failed to open: {message}')
        self.active = True

    def submit(self, entry, aec, ae_mode):
        if not self.active or self.closed or self.pending is not None:
            raise RuntimeError('sensor writer is inactive or already has a pending group')
        future = SensorWrite(self)
        # Pipe framing serializes the small immutable command before returning;
        # no feeder thread or capture-GIL handoff stands before child execution.
        self.commands.send(('write', (copy.deepcopy(entry), copy.deepcopy(aec), ae_mode)))
        self.pending = future
        return future

    def close(self):
        if self.closed:
            return
        with defer_cleanup_signals():
            self._close_owner()

    def _close_owner(self):
        pending_error = None
        try:
            if self.pending is not None:
                try:
                    self.pending.result()
                except BaseException as error:
                    pending_error = error
            try:
                self.commands.send(None)
            except (BrokenPipeError, OSError):
                pass
        finally:
            # Never terminate a process that might hold an I2C group. Transfers
            # have the same kernel bounds as the former thread implementation.
            # Even a callback exception cannot bypass actual owner exit.
            while self.process.exitcode is None:
                try:
                    self.process.join()
                except BaseException as error:
                    if pending_error is None:
                        pending_error = error
            self.commands.close()
            self.results.close()
            self.closed = True
        if pending_error is None and self.process.exitcode != 0:
            pending_error = RuntimeError(f'sensor writer exited with status {self.process.exitcode}')
        if pending_error is not None:
            raise pending_error
