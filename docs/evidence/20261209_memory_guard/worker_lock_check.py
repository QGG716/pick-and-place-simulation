"""The execution worker of a field configuration with memory_guard, in a spawned child process like the UI's
(controlled/service.py worker), with a fake transport: no SDK, no network, no robot, no valve. The child locks
its memory for real; this prints the controller capabilities' memory_lock record after a connect and after one
fake submit (the submit refreshes and requires the lock), then cancels and closes.
Usage (inside a field tree): PYTHONPATH=<tree>/src python worker_lock_check.py <config> <scratch record root>
"""
import json
import multiprocessing as mp
import sys
import threading
import time


class FakeTransport:
    def __init__(self, mapping, config):
        self.connected = False; self.capabilities = {}; self.sender = self; self.seq = 0; self.q = [0.]*6; self.stops = 0
    def connect(self, *a): self.connected = True; return self.capabilities
    @property
    def latest(self):
        if not self.connected: return None
        self.seq += 1
        return dict(source='LIVE', sequence=self.seq, received_s=time.monotonic(), q=self.q, velocity=[0.]*6, enabled=True, alarm=False)
    def rm_get_current_tool_frame(self): return 0, dict(name='Fake_tip', payload=self.payload)
    def arm(self): pass
    def check_limits(self, p): pass
    def send(self, q): self.q = q; return 0
    def request_stop(self): self.stops += 1
    def stop_result(self): return 0 if self.stops else None
    def disconnect(self): self.connected = False


def child(pipe, config, stop):
    import unloading_sim.workbench.controlled.service as svc
    from unloading_sim.workbench.controlled.trajectory import expected_controller_payload
    FakeTransport.payload = expected_controller_payload(config)
    svc.RealmanTransport = FakeTransport
    svc.worker(pipe, None, config, stop)


def main():
    from unloading_sim.workbench.single_carton.config import load
    from unloading_sim.workbench.controlled.trajectory import prepare, Limits
    c = load(sys.argv[1]); config = dict(c['execution'], record_root=sys.argv[2])
    assert config.get('memory_lock'), 'memory_guard.lock_execution_memory is not on in this configuration'
    ctx = mp.get_context('spawn'); parent, pipe = ctx.Pipe(); stop = ctx.Event()
    process = ctx.Process(target=child, args=(pipe, config, stop)); process.start(); pipe.close()
    ident = [0]
    def call(op, arg=None):
        ident[0] += 1; parent.send((ident[0], op, arg)); assert parent.poll(30), op
        _, ok, value = parent.recv(); return ok, value
    out = {}
    try:
        ok, caps = call('connect', ('fake', 0)); assert ok, caps
        out['after_start'] = dict(caps['memory_lock'])
        points = [dict(t=t, q=[q]*6, v=[0.]*6, a=[0.]*6) for t, q in [(0., 0.), (.13, .001), (.5, .002)]]
        limits = Limits((-3.,)*6, (3.,)*6, (.2,)*6, (1.,)*6)
        ok, task = call('submit', dict(prepared=prepare(points, limits, 10))); out['submit'] = 'ACCEPTED' if ok else task
        ok, status = call('feedback'); out['after_submit'] = dict(status['capabilities']['memory_lock'])
        if out['submit'] == 'ACCEPTED':
            call('cancel', task); deadline = time.monotonic() + 3
            while time.monotonic() < deadline and call('feedback')[1]['state'] not in ('CANCELLED', 'SUCCEEDED'):
                time.sleep(.01)
        call('close')
    finally:
        parent.close(); process.join(5)
        if process.is_alive(): process.terminate()
    print(json.dumps(out, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main()
