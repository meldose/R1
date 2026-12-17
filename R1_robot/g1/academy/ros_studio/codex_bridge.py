"""A local JSON-RPC client; no credential copying or rollout-file scraping."""
import collections
import json
import os
import queue
import shlex
import subprocess
import threading


class CodexBridge:
    def __init__(self):
        self.process = None
        self.lock = threading.RLock()
        self.start_lock = threading.Lock()
        self.pending = {}
        self.requests = {}
        self.events = collections.deque(maxlen=1000)
        self.sequence = 0
        self.counter = 0
        self.stderr = collections.deque(maxlen=20)

    def start(self):
        with self.start_lock:
            if self.process and self.process.poll() is None:
                return
            argv = shlex.split(os.environ.get('ROS_STUDIO_CODEX_COMMAND', 'codex app-server --listen stdio://'))
            self.process = subprocess.Popen(argv, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                            stderr=subprocess.PIPE, text=True, bufsize=1)
            self.requests.clear()
            threading.Thread(target=self._read, args=(self.process,), daemon=True).start()
            threading.Thread(target=self._errors, args=(self.process,), daemon=True).start()
            self.rpc('initialize', {'clientInfo': {'name': 'ros_studio', 'title': 'ROS Studio', 'version': '0.1.0'}, 'capabilities': {'experimentalApi': True}}, start=False)
            self.send({'method': 'initialized', 'params': {}})

    def _errors(self, process):
        for line in process.stderr:
            self.stderr.append(line[-2000:].rstrip())

    def _read(self, process):
        try:
            for line in process.stdout:
                try:
                    msg = json.loads(line)
                except json.JSONDecodeError:
                    continue
                with self.lock:
                    if 'id' in msg and 'method' not in msg:
                        waiter = self.pending.get(msg['id'])
                        if waiter:
                            waiter.put(msg)
                    else:
                        self.sequence += 1
                        self.events.append({'seq': self.sequence, **msg})
                        if 'id' in msg:
                            self.requests[str(msg['id'])] = msg
        finally:
            with self.lock:
                for waiter in self.pending.values():
                    waiter.put({'error': {'message': 'Codex connection closed. ' + '\n'.join(self.stderr)}})

    def send(self, message):
        with self.lock:
            self.process.stdin.write(json.dumps(message) + '\n')
            self.process.stdin.flush()

    def rpc(self, method, params, start=True):
        if start:
            self.start()
        with self.lock:
            self.counter += 1
            request_id = self.counter
            waiter = queue.Queue()
            self.pending[request_id] = waiter
        try:
            self.send({'id': request_id, 'method': method, 'params': params})
            result = waiter.get(timeout=40)
            if 'error' in result:
                raise RuntimeError(result['error'].get('message', str(result['error'])))
            return result['result']
        except queue.Empty:
            raise RuntimeError('Codex request timed out; check the local Codex login and app-server connection') from None
        finally:
            with self.lock:
                self.pending.pop(request_id, None)

    def notifications(self, thread_id, since=0):
        with self.lock:
            return {'events': [e for e in self.events if e['seq'] > since and e.get('params', {}).get('threadId') == thread_id],
                    'cursor': self.sequence,
                    'requests': [r for r in self.requests.values() if r.get('params', {}).get('threadId') == thread_id]}

    def respond(self, request_id, result):
        with self.lock:
            request = self.requests.pop(str(request_id), None)
            if not request:
                raise ValueError('Approval request is no longer pending')
            self.send({'id': request['id'], 'result': result})

    def close(self):
        if self.process and self.process.poll() is None:
            self.process.stdin.close()
            try:
                self.process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.process.terminate()
                self.process.wait(timeout=3)
