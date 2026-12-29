# SPDX-License-Identifier: MIT
"""Bounded optional RAM phases; formatting runs only after owner stop/error."""
import json
import math
import os
import threading
import time

_lock = threading.Lock()
_pending = []
_recorded = 0
_dropped = 0
_LIMIT = 248
_markers = 0  # up to8 accounting records keep total output <=256 records


def _copy(value, depth=0):
    if value is None or type(value) in (bool, int):
        return value
    if type(value) is float and math.isfinite(value):
        return value
    if type(value) is str and len(value) <= 512:
        return value
    if type(value) is dict and depth == 0 and len(value) <= 8:
        if any(type(k) is not str or len(k)>64 for k in value):
            raise ValueError('unbounded diagnostic key')
        return {k:_copy(v,1) for k,v in value.items()}
    raise ValueError('unbounded diagnostic field')


def emit(phase, source=None, **fields):
    global _recorded, _dropped
    if os.environ.get('CAMSS_STOCK_DIAGNOSTICS') != '1':
        return
    urgent=type(phase) is str and (phase.endswith('-error') or phase in ('algorithm-timeout','algorithm-eof'))
    if not _lock.acquire(False):
        _dropped = min(0xffffffff, _dropped+1)
        return
    try:
        if _recorded >= (_LIMIT if urgent else _LIMIT-8):
            raise ValueError('diagnostic buffer full')  # reserve8 first-error slots
        row = dict(schema='a52q-stock3a-phase-v1', phase=phase,
                   monotonic_ns=time.monotonic_ns(), pid=os.getpid(),
                   epoch=os.environ.get('CAMSS_STOCK_DIAG_EPOCH'),
                   configuration_sha256=os.environ.get('CAMSS_STOCK_DIAG_CONFIG'))
        if source is not None:
            row.update(sequence=source.get('sequence'), sha256=source.get('sha256'),
                       timestamp_ns=source.get('timestamp_ns'), submitted_ns=source.get('submitted_ns'))
        if type(phase) is not str or len(phase)>64 or len(fields)>12 or any(len(k)>64 for k in fields):
            raise ValueError('unbounded diagnostic fields')
        row.update({k:_copy(v) for k,v in fields.items()})
        if any(type(v) is str and len(v)>512 for v in row.values()):
            raise ValueError('unbounded diagnostic record')
        _pending.append(row)
        _recorded += 1
    except (TypeError, ValueError):
        _dropped = min(0xffffffff, _dropped+1)
    finally:
        _lock.release()
    if urgent:
        flush()


def status():
    return dict(recorded=_recorded,pending=len(_pending),dropped=_dropped)


def _restore(rows):
    global _pending,_dropped
    if _lock.acquire(False):
        try:_pending=rows+_pending
        finally:_lock.release()
    else:_dropped=min(0xffffffff,_dropped+len(rows))


def flush():
    global _pending, _dropped, _markers
    if not _lock.acquire(False):
        return status()
    try:
        rows,_pending = _pending,[]
    finally:
        _lock.release()
    try:
        nonblocking=not os.get_blocking(2)
    except InterruptedError:
        _restore(rows)
        raise
    except OSError:
        nonblocking=False
    for index,row in enumerate(rows):
        try:
            raw=('CAMSS_STOCK_DIAG '+json.dumps(row,separators=(',',':'),allow_nan=False)+'\n').encode()
            if not nonblocking or len(raw)>1024:
                _dropped = min(0xffffffff, _dropped+1)
            else:
                if os.write(2,raw)!=len(raw):_dropped=min(0xffffffff,_dropped+1)
        except InterruptedError:
            _restore(rows[index:])
            raise  # diagnostics cannot swallow owner cancellation
        except (OSError, TypeError, ValueError):
            _dropped = min(0xffffffff, _dropped+1)
    if _dropped and nonblocking and _markers<8:
        _markers+=1
        try:
            raw=('CAMSS_STOCK_DIAG '+json.dumps(dict(schema='a52q-stock3a-phase-v1',
                phase='diagnostic-dropped',records=_dropped,pid=os.getpid(),
                epoch=os.environ.get('CAMSS_STOCK_DIAG_EPOCH'),
                configuration_sha256=os.environ.get('CAMSS_STOCK_DIAG_CONFIG')),
                separators=(',',':'))+'\n').encode()
            os.write(2,raw)
        except InterruptedError:
            raise
        except OSError:
            pass
    return status()
