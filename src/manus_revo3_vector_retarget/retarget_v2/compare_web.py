"""Portable Three.js scene from the exact MuJoCo kinematic model, plus a local live feed."""
from base64 import b64encode
from contextlib import contextmanager
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
from threading import Condition, Thread

import mujoco
import numpy as np

from .range_profile import file_sha256


UI = Path(__file__).with_name('compare_ui')


def template():
    bundle = UI / 'dist/viewer.js'
    if not bundle.is_file():
        raise ValueError(f'Build the comparison viewer first: npm --prefix {UI} ci, then npm --prefix {UI} run build')
    html = (UI / 'index.html').read_text(encoding='utf-8')
    return (html.replace('/*STYLE*/', (UI / 'style.css').read_text(encoding='utf-8'))
            .replace('/*VIEWER*/', bundle.read_text(encoding='utf-8')))


def _binary(values, dtype):
    return b64encode(np.asarray(values, dtype=dtype).tobytes()).decode('ascii')


def geometry(robot):
    """Export local transforms (xyzw) and indexed geometry once, not per frame."""
    m = robot.model
    if (np.any(m.geom_type != mujoco.mjtGeom.mjGEOM_MESH) or np.any(m.body_jntnum > 1)
            or np.any(m.jnt_type != mujoco.mjtJoint.mjJNT_HINGE) or np.any(m.jnt_pos)
            or np.any(m.qpos0)):
        raise ValueError('Comparison requires the Revo3 mesh model with zero-origin hinge joints')
    bodies = []
    for i in range(1, m.nbody):
        body = dict(parent=int(m.body_parentid[i]), position=m.body_pos[i].tolist(),
                    rotation=np.roll(m.body_quat[i], -1).tolist(), name=m.body(i).name)
        if m.body_jntnum[i]:
            j = m.body_jntadr[i]
            body.update(joint=robot.joint_names.index(m.joint(j).name), axis=m.jnt_axis[j].tolist())
        bodies.append(body)
    meshes = []
    for i, mesh in enumerate(m.geom_dataid):
        v, f = m.mesh_vertadr[mesh], m.mesh_faceadr[mesh]
        meshes.append(dict(body=int(m.geom_bodyid[i]), position=m.geom_pos[i].tolist(),
                           rotation=np.roll(m.geom_quat[i], -1).tolist(),
                           vertices=_binary(m.mesh_vert[v:v + m.mesh_vertnum[mesh]], '<f4'),
                           indices=_binary(m.mesh_face[f:f + m.mesh_facenum[mesh]], '<u4')))
    return dict(bodies=bodies, meshes=meshes)


def page(html, robot, profile, path, replay=None):
    enter = np.asarray(profile.pinch_enter_m) * 1000
    data = dict(side=robot.hand_side, profile=Path(path).stem, sha256=file_sha256(path),
                on=enter.round(2).tolist(), off=(enter + profile.weights.pinch_band_m * 1000).round(2).tolist(),
                geometry=geometry(robot), replay=replay)
    payload = json.dumps(data, allow_nan=False, separators=(',', ':')).replace('<', r'\u003c')
    return html.replace('/*DATA*/', payload)


@contextmanager
def serve(html, port):
    """Loopback only. Slow / paused browsers never block the IK loop or queue frames."""
    condition = Condition()
    latest = None
    closed = False
    document = html.encode('utf-8')

    def publish(value):
        nonlocal latest
        event = b'data: ' + json.dumps(value, allow_nan=False).encode() + b'\n\n'
        with condition:
            latest = event
            condition.notify_all()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            if self.headers.get('Host') not in (f'127.0.0.1:{self.server.server_port}',
                                                f'localhost:{self.server.server_port}'):
                return self.send_error(403)
            if self.path not in ('/', '/events'):
                return self.send_error(404)
            self.send_response(200)
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Cross-Origin-Resource-Policy', 'same-origin')
            self.send_header('Content-Type', 'text/html; charset=utf-8' if self.path == '/' else 'text/event-stream')
            self.end_headers()
            try:
                if self.path == '/':
                    self.wfile.write(document)
                    return
                seen = None
                while True:
                    with condition:
                        changed = condition.wait_for(lambda: closed or latest is not seen, timeout=1.)
                        if closed:
                            return
                        seen = latest
                    self.wfile.write(seen if changed else b': heartbeat\n\n')
            except (BrokenPipeError, ConnectionResetError):
                pass

    with ThreadingHTTPServer(('127.0.0.1', port), Handler) as server:
        thread = Thread(target=server.serve_forever, daemon=True)
        thread.start()
        print(f'MANUS input only | http://127.0.0.1:{server.server_port}/ | Ctrl+C to finish', flush=True)
        try:
            yield publish
        finally:
            with condition:
                closed = True
                condition.notify_all()
            server.shutdown()
            thread.join()
