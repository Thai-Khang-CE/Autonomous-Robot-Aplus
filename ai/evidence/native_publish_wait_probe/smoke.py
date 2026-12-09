import ctypes
import json
from pathlib import Path
from threading import Event, Thread
from time import monotonic_ns

from native_wait_probe import NativeWaitProbe

fixture = ctypes.CDLL(str(Path(__file__).with_name("libtest_wait_fixture.so")))
probe = NativeWaitProbe()
ready = Event()


def hold():
    assert fixture.take_fixture_lock() == 0
    ready.set()
    fixture.hold_fixture_lock()
    assert fixture.release_fixture_lock() == 0


thread = Thread(target=hold)
thread.start()
assert ready.wait(1)
probe.begin()
start = monotonic_ns()
assert fixture.take_fixture_lock() == 0
elapsed = monotonic_ns() - start
assert fixture.release_fixture_lock() == 0
probe.end()
thread.join()
samples = probe.samples()
record = {"elapsed_ns": elapsed, "lock_calls": probe.lock_calls(),
          "dropped": probe.dropped(), "samples": samples}
print(json.dumps(record, indent=2))
assert probe.lock_calls() >= 1 and len(samples) == 1 and probe.dropped() == 0
assert samples[0]["elapsed_ns"] >= 40_000_000
assert samples[0]["module"].endswith("libtest_wait_fixture.so")
assert probe.lock_calls() >= 1
probe.begin()
assert fixture.take_fixture_lock() == 0
assert fixture.release_fixture_lock() == 0
probe.end()
assert not probe.samples()
