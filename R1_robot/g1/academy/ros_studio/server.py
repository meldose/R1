"""Local-only HTTP application. Python standard library; ROS/Codex are optional adapters."""
import argparse
import atexit
import json
import mimetypes
import os
from pathlib import Path
import secrets
import shlex
import shutil
import subprocess
import sys
import threading
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from .model import Workspace, require, ROS_NAME, sample
from .processes import Processes
from .codex_bridge import CodexBridge


class Application:
    def __init__(self, root, initial_graph=None):
        self.workspace = Workspace(root, initial_graph=initial_graph)
        self.processes = Processes()
        self.codex = CodexBridge()
        self.token = secrets.token_urlsafe(32)
        self.loaded_threads = set()
        self.sessions_path = self.workspace.root / 'sessions.json'
        self.lock = threading.RLock()
        self.sessions = json.loads(self.sessions_path.read_text()) if self.sessions_path.exists() else {}

    def session(self, component):
        with self.lock:
            folder = self.workspace.component_dir(component)
            self.workspace.sync()
            record = self.sessions.get(component)
            if record:
                self.codex.start()
                loaded_key = (self.codex.process.pid, record['thread_id'])
                if loaded_key not in self.loaded_threads:
                    self.codex.rpc('thread/resume', {'threadId': record['thread_id'], 'excludeTurns': True})
                    self.loaded_threads.add(loaded_key)
            else:
                result = self.codex.rpc('thread/start', {'cwd': str(folder), 'sandbox': 'workspace-write',
                    'approvalPolicy': 'on-request', 'historyMode': 'legacy', 'developerInstructions':
                    'This is a ROS Studio component session. Before each task read AGENTS.md, contract.json, ../../system.json and ../../dependencies.json. Implement the component within its declared interfaces.'})
                record = {'thread_id': result['thread']['id'], 'component': component, 'cwd': str(folder)}
                self.loaded_threads.add((self.codex.process.pid, record['thread_id']))
                self.sessions[component] = record
                self.workspace.write_json(self.sessions_path, self.sessions)
                self.codex.rpc('thread/name/set', {'threadId': record['thread_id'], 'name': 'ROS · ' + self.workspace.block(component)['name']})
            return record

    def api(self, method, path, data, query):
        w = self.workspace
        if method == 'GET' and path == '/api/state':
            return {'graph': w.read(), 'dependencies': w.dependencies(), 'sessions': self.sessions,
                    'workspace': str(w.root), 'ros': bool(shutil.which('ros2')), 'codex': bool(shutil.which('codex')),
                    'desktop_configured': bool(os.environ.get('ROS_STUDIO_DESKTOP_URL'))}
        if method == 'POST' and path == '/api/graph':
            with self.lock:
                old = {b['id']: b for b in w.read()['blocks']}
                new = {b['id']: b for b in data['blocks']}
                for key, b in old.items():
                    if b['kind'] == 'node' and self.processes.status(key)['state'] == 'running':
                        require(key in new, 'Stop a component before removing it')
                return w.save(data)
        if path == '/api/dependencies' and method == 'POST':
            with w.lock:
                w.dependency(data['name'], data.get('source'))
            return w.dependencies()
        if path == '/api/export' and method == 'POST':
            with w.lock:
                return {'path': w.export()}
        if path == '/api/run' and method == 'POST':
            with self.lock:
                target = data.get('component')
                nodes = [w.block(target)] if target else [b for b in w.read()['blocks'] if b['kind'] == 'node']
                require(all(b['kind'] == 'node' for b in nodes), 'Only nodes run; topics and services are interfaces')
                if data.get('action') == 'stop':
                    return {b['id']: self.processes.stop(b['id']) for b in nodes}
                require(data.get('action') == 'start', 'Unknown runtime action')
                require(shutil.which('ros2'), 'ROS 2 is unavailable. Source your ROS setup.bash before starting the app.')
                w.sync()
                result, started = {}, []
                try:
                    for b in nodes:
                        was_running = self.processes.status(b['id'])['state'] == 'running'
                        result[b['id']] = self.processes.start(b['id'], [sys.executable, '-u', str(w.root / 'runtime_node.py'), str(w.component_dir(b['id']) / 'contract.json')], cwd=str(w.root))
                        if not was_running:
                            started.append(b['id'])
                except Exception:
                    for key in started:
                        self.processes.stop(key)
                    raise
                return result
        if path == '/api/processes' and method == 'GET':
            return {b['id']: self.processes.status(b['id']) for b in w.read()['blocks'] if b['kind'] == 'node'}
        if path == '/api/topics' and method == 'GET':
            require(shutil.which('ros2'), 'ROS 2 CLI unavailable')
            output = subprocess.run(['ros2', 'topic', 'list', '-t', '--no-daemon', '--spin-time', '2'], capture_output=True, text=True, timeout=8)
            require(output.returncode == 0, output.stderr or 'Topic discovery failed')
            return {'output': output.stdout}
        if path == '/api/topic' and method == 'POST':
            if data.get('action') == 'stop':
                return self.processes.stop('_topic_echo')
            name = data.get('name', '')
            require(data.get('reliability', 'best_effort') in ('reliable', 'best_effort'), 'Invalid reliability')
            require(ROS_NAME.fullmatch(name), 'Invalid topic name')
            self.processes.stop('_topic_echo')
            return self.processes.start('_topic_echo', ['ros2', 'topic', 'echo', name, '--qos-reliability', data.get('reliability', 'best_effort')])
        if path == '/api/topic' and method == 'GET':
            return self.processes.status('_topic_echo')
        if path == '/api/session' and method == 'POST':
            return self.session(data['component'])
        if path == '/api/session/link' and method == 'POST':
            component = data['component']
            folder = w.component_dir(component)
            thread_id = data['thread_id'].strip()
            require(thread_id and len(thread_id) < 150, 'Invalid thread ID')
            result = self.codex.rpc('thread/read', {'threadId': thread_id})
            require(Path(result['thread']['cwd']).resolve() == folder.resolve(), 'The session must use this component directory as its working directory')
            record = {'thread_id': thread_id, 'component': component, 'cwd': str(folder)}
            with self.lock:
                self.sessions[component] = record
                w.write_json(self.sessions_path, self.sessions)
            return record
        if path.startswith('/api/chat'):
            component = data.get('component') if method == 'POST' else query.get('component', [''])[0]
            record = self.sessions.get(component)
            require(record is not None, 'Create or link this node’s Codex session first')
            tid = record['thread_id']
            if path == '/api/chat' and method == 'POST':
                text = data.get('text', '').strip()
                require(text and len(text) < 100000, 'Message must contain 1–100000 characters')
                self.session(component)
                return self.codex.rpc('turn/start', {'threadId': tid, 'input': [{'type': 'text', 'text': text}]})
            if path == '/api/chat/history':
                params = {'threadId': tid, 'limit': 50, 'sortDirection': 'desc'}
                if query.get('cursor', [''])[0]:
                    params['cursor'] = query['cursor'][0]
                try:
                    return self.codex.rpc('thread/items/list', params)
                except RuntimeError as exc:
                    if not any(word in str(exc).lower() for word in ('not supported', 'unknown', 'method not found')):
                        raise
                    result = self.codex.rpc('thread/read', {'threadId': tid, 'includeTurns': True})
                    items = [item for turn in result['thread'].get('turns', []) for item in turn.get('items', [])]
                    offset = int(query.get('cursor', ['0'])[0] or 0)
                    items.reverse()
                    return {'data': items[offset:offset + 50], 'nextCursor': str(offset + 50) if offset + 50 < len(items) else None}
            if path == '/api/chat/events':
                return self.codex.notifications(tid, int(query.get('since', ['0'])[0]))
            if path == '/api/chat/interrupt' and method == 'POST':
                return self.codex.rpc('turn/interrupt', {'threadId': tid, 'turnId': data['turn_id']})
            if path == '/api/chat/response' and method == 'POST':
                request = self.codex.requests.get(str(data['id']))
                require(request and request.get('params', {}).get('threadId') == tid, 'Request is not for this session')
                self.codex.respond(data['id'], data['result'])
                return {'ok': True}
        if path == '/api/desktop' and method == 'POST':
            record = self.session(data['component'])
            template = os.environ.get('ROS_STUDIO_DESKTOP_URL', '')
            url = template.replace('{thread_id}', urllib.parse.quote(record['thread_id'], safe='')).replace('{cwd}', urllib.parse.quote(record['cwd'], safe='')) if template else None
            return {'url': url, 'command': shlex.join(['codex', '-C', record['cwd'], 'resume', record['thread_id']]), **record}
        raise ValueError('Unknown API route')

    def close(self):
        self.processes.close()
        self.codex.close()


def make_handler(app):
    static = Path(__file__).with_name('static')
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass

        def reply(self, status, body, content_type='application/json'):
            raw = json.dumps(body, allow_nan=False).encode() if content_type == 'application/json' else body
            self.send_response(status)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(raw)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.send_header('Content-Security-Policy', "default-src 'self'; script-src 'self'; style-src 'self' 'unsafe-inline'; img-src 'self' data:; connect-src 'self'; frame-ancestors 'none'; base-uri 'none'")
            self.end_headers()
            self.wfile.write(raw)

        def handle_request(self, method):
            try:
                expected_host = f'127.0.0.1:{self.server.server_port}'
                allowed = (expected_host, f'localhost:{self.server.server_port}')
                if getattr(self.server, 'studio_network', False):
                    # Network mode (--host 0.0.0.0): accept any Host, but still require same-origin.
                    allowed = (self.headers.get('Host', ''),)
                require(self.headers.get('Host') in allowed, 'Invalid Host header; use localhost')
                origin = self.headers.get('Origin')
                require(not origin or origin in tuple('http://' + host for host in allowed), 'Cross-origin access denied')
                parts = urllib.parse.urlsplit(self.path)
                if not parts.path.startswith('/api/'):
                    require(method == 'GET', 'Invalid method')
                    names = {'/': 'index.html', '/app.js': 'app.js', '/style.css': 'style.css'}
                    require(parts.path in names, 'Not found')
                    file = static / names[parts.path]
                    raw = file.read_bytes()
                    if parts.path == '/':
                        raw = raw.replace(b'__TOKEN__', app.token.encode())
                    return self.reply(200, raw, mimetypes.guess_type(file.name)[0] or 'text/plain')
                require(secrets.compare_digest(self.headers.get('X-Studio-Token', ''), app.token), 'Invalid local session token')
                data = {}
                if method == 'POST':
                    require(self.headers.get('Content-Type', '').startswith('application/json'), 'Expected JSON')
                    size = int(self.headers.get('Content-Length', 0))
                    require(0 < size <= 4_000_000, 'Invalid request size')
                    data = json.loads(self.rfile.read(size))
                result = app.api(method, parts.path, data, urllib.parse.parse_qs(parts.query))
                self.reply(200, result)
            except (ValueError, KeyError, TypeError, SyntaxError) as exc:
                self.reply(400, {'error': str(exc)})
            except Exception as exc:
                self.reply(503, {'error': str(exc)})

        def do_GET(self):
            self.handle_request('GET')

        def do_POST(self):
            self.handle_request('POST')
    return Handler


def main():
    parser = argparse.ArgumentParser(description='ROS Studio — local visual system editor')
    parser.add_argument('--workspace', default=str(Path(__file__).parent / 'workspace'))
    parser.add_argument('--preset', choices=['g1', 'demo'], default='g1', help='Design for a new workspace; existing saved graphs are preserved')
    parser.add_argument('--port', type=int, default=8765)
    parser.add_argument('--host', default='127.0.0.1', help='Bind address, e.g. 0.0.0.0 for network access (no authentication!)')
    args = parser.parse_args()
    app = Application(args.workspace, initial_graph=sample() if args.preset == 'demo' else None)
    atexit.register(app.close)
    server = ThreadingHTTPServer((args.host, args.port), make_handler(app))
    server.studio_network = args.host not in ('127.0.0.1', 'localhost', '::1')
    print(f'ROS Studio: http://{args.host}:{server.server_port}', flush=True)
    if server.studio_network:
        print('WARNING: reachable from the network without authentication; anyone who can open '
              'the page can run nodes and Codex sessions on this machine.', flush=True)
    print(f'Workspace: {app.workspace.root}', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        app.close()


if __name__ == '__main__':
    main()
