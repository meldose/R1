"""Owned process groups with bounded output and deterministic cleanup."""
import collections
import os
import signal
import subprocess
import threading
import time


class Processes:
    def __init__(self):
        self.lock = threading.RLock()
        self.jobs = {}

    def start(self, key, argv, cwd=None):
        with self.lock:
            old = self.jobs.get(key)
            if old and old['process'].poll() is None:
                return self.status(key)
            proc = subprocess.Popen(argv, cwd=cwd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                    text=True, bufsize=1, start_new_session=True)
            job = {'process': proc, 'lines': collections.deque(maxlen=500), 'started': time.time(), 'argv': argv}
            self.jobs[key] = job
            def read():
                for line in iter(proc.stdout.readline, ''):
                    with self.lock:
                        job['lines'].append(line[-16000:].rstrip())
                proc.stdout.close()
            threading.Thread(target=read, daemon=True).start()
            return self.status(key)

    def stop(self, key):
        with self.lock:
            job = self.jobs.get(key)
            if not job:
                return {'state': 'stopped', 'lines': []}
            proc = job['process']
            if proc.poll() is None:
                for sig, timeout in [(signal.SIGINT, 2), (signal.SIGTERM, 1), (signal.SIGKILL, 1)]:
                    try:
                        os.killpg(proc.pid, sig)
                        proc.wait(timeout=timeout)
                        break
                    except ProcessLookupError:
                        break
                    except subprocess.TimeoutExpired:
                        continue
            return self.status(key)

    def status(self, key):
        with self.lock:
            job = self.jobs.get(key)
            if not job:
                return {'state': 'stopped', 'lines': []}
            code = job['process'].poll()
            return {'state': 'running' if code is None else ('stopped' if code in (0, -2, -15) else 'failed'),
                    'pid': job['process'].pid, 'exit_code': code, 'lines': list(job['lines']), 'started': job['started']}

    def close(self):
        for key in list(self.jobs):
            self.stop(key)
