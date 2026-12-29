"""Resident stock 3A observer for the full mode of each camera sensor (camss_stock_profiles.py).

Keeps explicit request history with the s3a3-validated feedback phase. Startup
sensitivities/WB and antibanding policy come from a supplied configuration.
This observer never writes sensor or ISP controls; its outputs are hypothetical
when the camera continues with independently selected exposure/ISP settings.
"""
import contextlib
import copy
import fcntl
import math
import multiprocessing
import os
import queue
import re
import select
import signal
import struct
import time
import traceback

from camss_stock_aec import StockAecSession, encode_statistics, record
from camss_stock_awb import StockAwbSession, encode_frame
from camss_stock_diagnostics import emit, flush
from camss_stock_profiles import PROFILES


def setparam(kind, payload):
    return record(1, kind, payload)


class Stock3aObserver:
    def __init__(self, config, *, retain_observations=True, encoded_binding=None):
        if type(retain_observations) is not bool:
            raise ValueError('3A observation retention must be boolean')
        self.retain_observations = retain_observations
        if config.get('profile') not in PROFILES:
            raise ValueError('unsupported stock 3A profile')
        self.profile = PROFILES[config['profile']]
        # Import before camera streaming; first-frame module loading must not
        # consume the processing deadline.
        from camss_stock_qcis import encode_qcis, backend_info, validate_binding
        from camss_stock_qcis import encode_prepared_statistics
        self.encode_qcis = encode_qcis
        encoding = backend_info()
        self.encoding = encoding
        self.encoded_binding = None if encoded_binding is None else validate_binding(encoded_binding)
        self.encode_prepared_statistics = encode_prepared_statistics
        self.config = copy.deepcopy(config)
        self.delay = config.get('pipeline_delay', 3)
        if type(self.delay) is not int or self.delay not in (3, 4):
            raise ValueError('stock 3A pipeline delay must explicitly use the stock 3 or experimental mainline 4')
        sensitivity = config['aec_startup_sensitivity']
        warm = config['awb_startup']
        if (len(sensitivity) != 3 or len(warm['rgb']) != 3
                or any(type(x) not in (int, float) or not math.isfinite(x) or not 0 < x <= 3.4e38
                       for x in [*sensitivity, *warm['rgb']])
                or type(warm['cct']) is not int or not 1 <= warm['cct'] <= 0xffffffff):
            raise ValueError('invalid explicit 3A startup state')
        self.antibanding = config['antibanding']
        if (not isinstance(self.antibanding, list) or not self.antibanding
                or any(not isinstance(x, list) or len(x) != 2 or type(x[0]) is not int
                       or x[0] < 1 or type(x[1]) is not int or x[1] not in (0, 1, 2, 3)
                       for x in self.antibanding)
                or self.antibanding[0][0] != 1
                or any(a[0] >= b[0] for a, b in zip(self.antibanding, self.antibanding[1:]))):
            raise ValueError('invalid explicit antibanding timeline')
        if config['awb_metadata'] not in ('zero', 'previous-aec'):
            raise ValueError('AWB metadata policy must be explicit')
        self.previous_awb = copy.deepcopy(warm)
        self.previous_sequence = -1
        self.resources = contextlib.ExitStack()
        self.record = dict(scope='live statistics observer; no sensor/ISP writes',
                           config=copy.deepcopy(config), encoding=encoding, pipeline_delay=self.delay,
                           startup=[], observations=[])
        try:
            self.aec = self.resources.enter_context(StockAecSession(config['aec_command']))
            self.awb = self.resources.enter_context(StockAwbSession(config['awb_command']))
            startup = (setparam(17, self.profile.sensor_info) + setparam(23, self.profile.crop)
                       + setparam(7, struct.pack('<2f', 30.0, self.profile.lowest_fps)) + setparam(24, bytes([self.delay]))
                       + setparam(0, struct.pack('<I', 1))
                       + setparam(21, struct.pack('<3fI', *sensitivity, 2)) + record(3, 0))
            modes = b''.join(struct.pack('<2I', i, value) for i, value in enumerate([0, 1, 3, 0, 0, 0, 0]))
            for request in range(1, self.delay+1):
                payload = (startup + record(4, 0, modes)) if request == 1 else b''
                payload += self._metadata(request) + encode_statistics(None, request)
                self.previous_aec = self.aec.update(request, payload)
                self.record['startup'].append(copy.deepcopy(self.previous_aec))
        except BaseException:
            self.close()
            raise

    def _metadata(self, request):
        gains = [0, 0, 0] if request == 1 else self.previous_awb['rgb']
        cct = 0 if request == 1 else self.previous_awb['cct']
        flicker = next(value for start, value in reversed(self.antibanding) if start <= request)
        return (setparam(17, self.profile.sensor_info) + setparam(23, self.profile.crop)
                + setparam(35, struct.pack('<Q', request))
                + setparam(11, struct.pack('<I3fI', 1, *gains, cct))
                + setparam(2, struct.pack('<I', 1)) + setparam(4, struct.pack('<I', flicker)))

    def observe(self, frame):
        sequence = frame['sequence']
        if (type(sequence) is not int or sequence != self.previous_sequence+1
                or not 0 <= sequence <= 0xffffffff-self.delay-1):
            self.record['failure'] = dict(expected_sequence=self.previous_sequence+1, observed_sequence=sequence)
            raise ValueError(f'stock 3A observer expected hardware sequence {self.previous_sequence+1}, got {sequence}')
        if not isinstance(frame['sha256'], str) or not re.fullmatch('[0-9a-f]{64}', frame['sha256']):
            raise ValueError('invalid QCIS source hash')
        request = sequence+self.delay+1
        started = time.monotonic_ns()
        emit('worker-start',frame,request=request)
        metadata = dict(lux=self.previous_aec['lux'], settled=0, exposure_ns=0)
        if self.config['awb_metadata'] == 'previous-aec':
            metadata.update(settled=self.previous_aec['settled'], exposure_ns=self.previous_aec['exposure_ns'])
        try:
            if '_encoded_statistics' in frame:
                aec_payload, awb_payload = self.encode_prepared_statistics(
                    frame, request, metadata, self.encoded_binding, self.encoding)
            elif '_qcis' in frame:
                aec_payload, awb_payload = self.encode_qcis(
                    frame, request, metadata, require_measurements=True, profile=self.profile)
            else:
                aec_payload = encode_statistics(frame, request)
                # Validate both algorithm inputs before either native process
                # receives this physical source. The header still uses the
                # actual preceding AEC state captured above, never this result.
                awb_payload = encode_frame(dict(frame, sequence=sequence+1), request, metadata)
                from camss_stock_qcis import require_feedback_measurements
                require_feedback_measurements(memoryview(aec_payload)[32:],
                                              memoryview(awb_payload)[32:])
            encoded_ns = time.monotonic_ns()
            emit('encode-done',frame,request=request,elapsed_ns=encoded_ns-started)
            emit('aec-start',frame,request=request)
            aec = self.aec.update(request, self._metadata(request) + aec_payload)
            aec_done_ns = time.monotonic_ns()
            emit('aec-done',frame,request=request,elapsed_ns=aec_done_ns-encoded_ns,native_process_ns=aec.get('process_ns'))
            # Preserve physical sequence and SHA in the evidence. The AWB wire
            # protocol uses one-based statistics identities, independently of N.
            emit('awb-start',frame,request=request)
            awb = self.awb._update_encoded(awb_payload, request, sequence+1)
            emit('awb-done',frame,request=request,elapsed_ns=time.monotonic_ns()-aec_done_ns,native_process_ns=awb.get('process_ns'))
        except BaseException as error:
            emit('worker-error',frame,request=request,error=type(error).__name__,detail=str(error)[:160])
            self.close()
            raise
        result = dict(sequence=sequence, statistics_request=sequence+1, request=request,
                      stats_sha256=frame['sha256'], stats_timestamp_us=frame.get('timestamp_us'),
                      submitted_ns=frame.get('submitted_ns'),
                      started_ns=started, finished_ns=time.monotonic_ns(),
                      encoded_ns=encoded_ns, aec_done_ns=aec_done_ns,
                      aec=aec, awb=awb, awb_input=metadata)
        self.previous_sequence, self.previous_aec, self.previous_awb = sequence, aec, awb
        if self.retain_observations:
            self.record['observations'].append(result)
        return result

    def close(self):
        self.resources.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


def _observe_worker(config, inputs, outputs, retain_observations=True, encoded_binding=None):
    def interrupted(signum, frame):
        raise InterruptedError('stock 3A worker interrupted')
    signal.signal(signal.SIGTERM, interrupted)
    try:
        with Stock3aObserver(config, retain_observations=retain_observations,
                             encoded_binding=encoded_binding) as observer:
            outputs.put(('ready', copy.deepcopy(observer.record)))
            while True:
                frame = inputs.get()
                if frame is None:
                    break
                if frame == ('warm',):
                    outputs.put(('warm', None))
                    continue
                outputs.put(('frame', observer.observe(frame)))
        outputs.put(('done', None))
    except BaseException as error:
        emit('worker-process-error',error=type(error).__name__,detail=str(error)[:160])
        outputs.put(('error', traceback.format_exc()))
    finally:
        from camss_sensor_writer import defer_cleanup_signals
        with defer_cleanup_signals():
            flush()


def _prepare_worker_input_pipe(fd):
    """Best-effort bounded capacity before any worker/feeder exists.

    Queue's eight-item semaphore and byte protocol are unchanged. An already
    larger pipe is preserved; this function never requests more than512KiB.
    """
    target=512*1024
    info=dict(requested_bytes=target,default_bytes=None,actual_bytes=None,error=None)
    try:
        before=fcntl.fcntl(fd,fcntl.F_GETPIPE_SZ)
        info.update(default_bytes=before,actual_bytes=before)
        if before<target:
            info['actual_bytes']=fcntl.fcntl(fd,fcntl.F_SETPIPE_SZ,target)
            actual=fcntl.fcntl(fd,fcntl.F_GETPIPE_SZ);info['actual_bytes']=actual
            if actual>target:
                # Defensive kernel/provider anomaly; restore the old bound.
                try:
                    info['actual_bytes']=fcntl.fcntl(fd,fcntl.F_SETPIPE_SZ,before)
                    info['actual_bytes']=fcntl.fcntl(fd,fcntl.F_GETPIPE_SZ)
                except InterruptedError:
                    raise
                except OSError as error:
                    raise RuntimeError('cannot restore oversized worker pipe') from error
                if info['actual_bytes']!=before:raise RuntimeError('original worker pipe capacity not restored')
                info['error']=dict(kind='oversized-result',detail='requested capacity exceeded; original capacity restored')
            elif actual<target:
                info['error']=dict(kind='unchanged-capacity',detail='kernel did not enlarge input pipe')
    except InterruptedError:
        raise
    except OSError as error:
        info['error']=dict(errno=error.errno,detail=str(error)[:160])
    return info


def _reap_worker(process):
    if process.is_alive():
        process.terminate();process.join(timeout=8)
    if process.is_alive():
        process.kill();process.join(timeout=3)
    if process.is_alive():
        raise RuntimeError('stock 3A worker remains alive; queues retained')


def _close_reaped_queue(q):
    """Only after child reap; let an active feeder close its own Connections."""
    q.close()
    thread=q._thread
    if thread is None:
        q._reader.close();q._writer.close()
        return
    thread.join(timeout=2)
    if not thread.is_alive():return
    # An aborted child can leave an unread >pipe-sized snapshot. Drain bytes
    # through a distinct descriptor, never race the feeder's reader_close().
    try:drain_fd=os.dup(q._reader.fileno())
    except OSError:drain_fd=None
    if drain_fd is not None:
        try:
            os.set_blocking(drain_fd,False);deadline=time.monotonic()+3
            while thread.is_alive() and time.monotonic()<deadline:
                if select.select([drain_fd],[],[],.05)[0]:
                    try:os.read(drain_fd,65536)
                    except BlockingIOError:pass
        finally:os.close(drain_fd)
    thread.join(timeout=.2)
    if thread.is_alive():
        raise RuntimeError('stock 3A queue feeder did not quiesce; endpoints retained')


class Stock3aWorker:
    """Bounded process pipeline; never drop or coalesce algorithm inputs.

    Spawn avoids inheriting V4L2 mappings/descriptors. QCIS bytes and metadata
    are read-only after submission. Results retain the physical source hash
    and sequence, independently of when the capture owner drains the worker.
    """
    def __init__(self, config, capacity=8, *, retain_observations=True, admission_epoch=None):
        if type(retain_observations) is not bool:
            raise ValueError('3A observation retention must be boolean')
        self.retain_observations = retain_observations
        if admission_epoch is None:
            self.encoded_binding = None
        else:
            from camss_stock_qcis import validate_binding
            # Generated by this Worker, independently of per-frame tokens.
            # A reused numeric epoch still cannot reuse an older instance.
            self.encoded_binding = validate_binding((admission_epoch, os.urandom(32)))
        if type(capacity) is not int or not 1 <= capacity <= 64:
            raise ValueError('stock 3A worker capacity must be in 1..64')
        self.record = dict(scope='live statistics observer; no sensor/ISP writes',
                           config=copy.deepcopy(config), startup=[], observations=[])
        self.capacity, self.submitted, self.received = capacity, 0, 0
        self.stopping, self.done, self.failed = False, False, False
        ctx = multiprocessing.get_context('spawn')
        self.inputs = self.outputs = self.process = None
        try:
            self.inputs = ctx.Queue(capacity)
            self.outputs = ctx.Queue(capacity+2)
            input_pipe=_prepare_worker_input_pipe(self.inputs._writer.fileno())
            emit('worker-input-pipe',**input_pipe)
            self.process = ctx.Process(target=_observe_worker, args=(config, self.inputs, self.outputs,
                                       retain_observations, self.encoded_binding))
            self.process.start()
        except BaseException:
            from camss_sensor_writer import defer_cleanup_signals
            with defer_cleanup_signals():
                if self.process is not None and self.process.pid is not None:
                    _reap_worker(self.process)
                for q in (self.inputs,self.outputs):
                    if q is not None:
                        _close_reaped_queue(q)
            raise
        try:
            message = self.outputs.get(timeout=20)
            if message[0] != 'ready':
                self.failed = True
                self.record['failure'] = message[1]
                raise RuntimeError(f'stock 3A startup failed: {message}')
            self.record = message[1]
            # Queue creates its feeder thread on the first put. Complete a
            # round trip before STREAMON so first-frame delivery pays neither
            # thread creation nor the initial input-pipe scheduling cost.
            self.inputs.put(('warm',), timeout=3)
            if self.outputs.get(timeout=3) != ('warm', None):
                raise RuntimeError('stock 3A input transport did not warm up')
            self.record.update(transport='bounded spawned process', queue_capacity=capacity,
                               max_pending=0, input_transport_warmed_before_stream=True,
                               input_pipe=input_pipe)
        except BaseException:
            self.close()
            raise

    def _consume(self, message):
        kind, data = message
        if kind == 'frame':
            if data['sequence'] != self.received:
                raise RuntimeError('out-of-order stock 3A worker result')
            manual = getattr(self, 'manual', None)
            if manual is not None:
                data = manual.transform(data)
            if getattr(self, 'retain_observations', True):
                self.record['observations'].append(data)
            self.received += 1
            # Queue already transferred ownership. Callers that publish a
            # separate mutable reply (e.g. admission) take their own copy.
            return data
        elif kind == 'done':
            self.done = True
        else:
            self.failed = True
            self.record['failure'] = data
            raise RuntimeError(f'stock 3A worker failed: {data}')

    def drain(self):
        frames = []
        while True:
            try:
                result = self._consume(self.outputs.get_nowait())
                if result is not None:
                    frames.append(result)
            except queue.Empty:
                return frames

    @property
    def result_fd(self):
        # CPython multiprocessing Queue's pipe is selectable. Reading still
        # goes through Queue, preserving framing and its bounded feeder.
        return self.outputs._reader.fileno()

    def observe(self, frame):
        frames = self.drain()
        if self.stopping or self.failed:
            raise RuntimeError('stock 3A worker is stopped')
        if self.submitted - self.received >= self.capacity:
            raise BufferError('stock 3A worker cannot keep up with capture')
        if '_encoded_statistics' in frame:
            from camss_stock_qcis import validate_statistics
            # Check immutable shape/source/ownership before the feeder can
            # outlive the producer call. The child verifies the body digest.
            validate_statistics(frame, frame['sequence']+self.record['pipeline_delay']+1,
                                self.encoded_binding, self.record['encoding'], verify_digest=False)
        submitted=dict(frame, submitted_ns=time.monotonic_ns())
        self.inputs.put_nowait(submitted)
        emit('worker-submit',submitted,pending=self.submitted-self.received+1)
        self.submitted += 1
        self.record['max_pending'] = max(self.record['max_pending'], self.submitted-self.received)
        return frames

    def finish(self, timeout=20):
        deadline = time.monotonic()+timeout
        while not self.done:
            self.drain()
            if self.done:
                break
            if not self.stopping:
                try:
                    self.inputs.put_nowait(None)
                    self.stopping = True
                except queue.Full:
                    pass
            remaining = deadline-time.monotonic()
            if remaining <= 0:
                raise TimeoutError('stock 3A worker did not drain')
            try:
                self._consume(self.outputs.get(timeout=min(remaining, .1)))
            except queue.Empty:
                if not self.process.is_alive():
                    raise RuntimeError('stock 3A worker exited without completion')
        self.process.join(timeout=3)
        if self.process.exitcode != 0 or self.received != self.submitted:
            raise RuntimeError('stock 3A worker lost a result')

    def close(self):
        try:
            if not self.done and not self.failed and self.process.is_alive():
                self.finish()
        finally:
            if self.failed:
                # An error message is emitted after the algorithm contexts
                # have unwound. Allow the queue feeder to finish naturally;
                # immediate SIGTERM can interrupt multiprocessing finalizers.
                self.process.join(timeout=3)
            # A timeout never authorizes pipe teardown beneath a live child.
            _reap_worker(self.process)
            first=None
            for q in (self.inputs,self.outputs):
                try:_close_reaped_queue(q)
                except BaseException as error:
                    if first is None:first=error
            if first is not None:raise first

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
