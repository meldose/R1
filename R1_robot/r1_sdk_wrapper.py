"""R1 state, model-based arm IK and peripheral diagnostics.

The joint maps follow the bundled Unitree A5/A7 examples. Locomotion and
mode methods send commands; IK is offline. See R1_WRAPPER.md.
"""
from pathlib import Path
import math
import time

_ARM = ('shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow', 'wrist_roll', 'wrist_pitch', 'wrist_yaw')
_LEG = ('hip_pitch', 'hip_roll', 'hip_yaw', 'knee', 'ankle_pitch', 'ankle_roll')
MODEL_PATH = Path(__file__).resolve().parent / 'mujoco_r1/model/R1_C++.xml'


def joint_map(model, full_body=False):
    """Return the vendor arm/head map; optionally add the generic R1 body."""
    if model not in ('A5', 'A7'):
        raise ValueError('model must be A5 or A7')
    if full_body and model != 'A5':
        raise ValueError('the bundled generic full-body example uses A5 arms; A7 body mapping is unverified')
    result = {}
    if full_body:
        result.update({f'{side}_{name}': base + i for side, base in (('left', 0), ('right', 6)) for i, name in enumerate(_LEG)})
        result.update({'waist_roll': 12, 'waist_yaw': 13})
    count = 5 if model == 'A5' else 7
    result.update({f'{side}_{name}': base + i for side, base in (('left', 15), ('right', 22)) for i, name in enumerate(_ARM[:count])})
    result.update({'head_pitch': 29, 'head_yaw': 30})
    return result


class R1:
    def __init__(self, interface=None, model='A5', *, full_body=False):
        self.joints = joint_map(model, full_body=full_body)
        self.model = model
        self.interface = interface
        self._subscriber = None
        self._state = None
        self._received = None
        self._sample = None
        self._loco = None

    def connect(self):
        """Start listening to lowstate. DDS initialization is process-wide."""
        if not self.interface:
            raise ValueError('a robot network interface is required')
        if self._subscriber is not None:
            return
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
        ChannelFactoryInitialize(0, self.interface)
        subscriber = ChannelSubscriber('rt/lowstate', LowState_)
        try:
            subscriber.Init(self._on_state, 10)
        except BaseException:
            try:
                subscriber.Close()
            except Exception:
                pass
            self._sample = None
            raise
        self._subscriber = subscriber

    def _on_state(self, state):
        self._sample = (state, time.monotonic())

    def joint_state(self, timeout=5.0, max_age=1.0):
        """Return positions, velocities and estimated torques from fresh feedback."""
        if not math.isfinite(timeout) or timeout < 0 or not math.isfinite(max_age) or max_age <= 0:
            raise ValueError('timeout must be nonnegative and max_age positive')
        if self._subscriber is None:
            raise RuntimeError('call connect() first')
        state = self._fresh_state(timeout, max_age)
        return self._joint_values(state)

    def _fresh_state(self, timeout, max_age):
        deadline = time.monotonic() + timeout
        while True:
            sample = self._sample
            if sample is not None and time.monotonic() - sample[1] <= max_age:
                return sample[0]
            if time.monotonic() >= deadline:
                raise TimeoutError('no fresh rt/lowstate received')
            time.sleep(0.01)

    def _joint_values(self, state):
        return {name: {'slot': slot, 'q': state.motor_state[slot].q,
                       'dq': state.motor_state[slot].dq, 'tau_est': state.motor_state[slot].tau_est}
                for name, slot in self.joints.items()}

    def close(self):
        subscriber = self._subscriber
        self._subscriber = None
        try:
            if subscriber is not None:
                subscriber.Close()
        finally:
            self._state = self._received = None
            self._sample = None
            self._loco = None

    def get_lowstate(self, timeout=5.0, max_age=1.0):
        """Return a fresh R1 motor snapshot and IMU readings."""
        if not math.isfinite(timeout) or timeout < 0 or not math.isfinite(max_age) or max_age <= 0:
            raise ValueError('timeout must be nonnegative and max_age positive')
        if self._subscriber is None:
            raise RuntimeError('call connect() first')
        state = self._fresh_state(timeout, max_age)
        joints = self._joint_values(state)
        imu = state.imu_state
        return {'tick': state.tick, 'mode_machine': state.mode_machine,
                'joints': joints,
                'imu': {'rpy': list(imu.rpy), 'gyro': list(imu.gyroscope),
                        'acc': list(imu.accelerometer)}}

    def get_joint_positions(self, joints=None, timeout=5.0, max_age=1.0):
        """Return joint angles in radians, keyed by R1 joint name."""
        state = self.joint_state(timeout=timeout, max_age=max_age)
        names = state if joints is None else joints
        return {name: float(state[name]['q']) for name in names}

    def get_imus(self, timeout=5.0, max_age=1.0):
        return self.get_lowstate(timeout, max_age)['imu']

    def _loco_client(self):
        if self._subscriber is None:
            raise RuntimeError('call connect() first')
        if self._loco is None:
            from unitree_sdk2py.r1.loco.r1_loco_client import LocoClient
            client = LocoClient()
            client.SetTimeout(5.0)
            client.Init()
            self._loco = client
        return self._loco

    def set_fsm(self, mode):
        """Request a documented R1 mode; return the SDK response code."""
        modes = {'zero_torque': 0, 'damp': 1, 'stance': 4, 'start': 811,
                 'lie_to_stand': 701, 'stand_to_lie': 702}
        if mode not in modes:
            raise ValueError(f'unknown R1 mode: {mode!r}')
        return self._loco_client().SetFsmId(modes[mode])

    def execute_arm_action(self, action):
        actions = {'wave': 0, 'wave_turn': 1, 'shake_start': 2, 'shake_end': 3}
        if action not in actions:
            raise ValueError(f'unknown R1 arm action: {action!r}')
        return self._loco_client().SetTaskId(actions[action])

    def loco_stop(self):
        return self._loco_client().SetVelocity(0.0, 0.0, 0.0, 1.0)

    def loco_move(self, vx, vy, vyaw, duration_s=1.0):
        """Request bounded-duration locomotion and then send a stop request."""
        values = (vx, vy, vyaw, duration_s)
        if not all(math.isfinite(v) for v in values):
            raise ValueError('velocity and duration must be finite')
        if abs(vx) > 0.3 or abs(vy) > 0.3 or abs(vyaw) > 0.5 or not 0 < duration_s <= 2:
            raise ValueError('limits: |vx|, |vy| <= 0.3, |vyaw| <= 0.5, duration in (0, 2]')
        client = self._loco_client()
        try:
            code = client.SetVelocity(vx, vy, vyaw, duration_s)
            if code == 0:
                time.sleep(duration_s)
        finally:
            stop_code = self.loco_stop()
        return {'move': code, 'stop': stop_code}

    def __enter__(self):
        self.connect()
        return self

    def __exit__(self, *_):
        self.close()

    def arm_ik(self, side, target, seed=None, *, model_path=MODEL_PATH, tolerance=0.005, iterations=200):
        """Position-only A5 wrist-origin IK in MuJoCo world coordinates (metres).

        Returns joint angles and residual; this is an offline model calculation.
        The bundled model has only A5 arm kinematics and no gripper/tool frame.
        """
        if self.model != 'A5':
            raise ValueError('the bundled model does not contain A7 arm kinematics')
        if side not in ('left', 'right'):
            raise ValueError('side must be left or right')
        import numpy as np
        import mujoco
        target = np.asarray(target, dtype=float)
        if target.shape != (3,) or not np.isfinite(target).all():
            raise ValueError('target must contain three finite coordinates')
        if not math.isfinite(tolerance) or tolerance <= 0 or not isinstance(iterations, int) or iterations <= 0:
            raise ValueError('tolerance and iterations must be positive')
        model = mujoco.MjModel.from_xml_path(str(model_path))
        data = mujoco.MjData(model)
        names = [f'{side}_{name}' for name in _ARM[:5]]
        ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n + '_joint') for n in names]
        body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f'{side}_wrist_roll_link')
        if min(ids) < 0 or body < 0:
            raise ValueError('model does not contain the expected A5 joints and wrist body')
        qpos = model.jnt_qposadr[ids]
        dofs = model.jnt_dofadr[ids]
        if seed is not None:
            values = np.asarray(seed, dtype=float)
            if values.shape != (5,) or not np.isfinite(values).all():
                raise ValueError('seed must contain five finite joint angles')
            data.qpos[qpos] = values
        data.qpos[qpos] = np.clip(data.qpos[qpos], model.jnt_range[ids, 0], model.jnt_range[ids, 1])
        jacp = np.zeros((3, model.nv))
        jacr = np.zeros((3, model.nv))
        for _ in range(iterations):
            mujoco.mj_forward(model, data)
            error = target - data.xpos[body]
            if np.linalg.norm(error) <= tolerance:
                break
            mujoco.mj_jacBody(model, data, jacp, jacr, body)
            jac = jacp[:, dofs]
            step = jac.T @ np.linalg.solve(jac @ jac.T + 0.01**2 * np.eye(3), error)
            data.qpos[qpos] = np.clip(data.qpos[qpos] + np.clip(step, -0.1, 0.1), model.jnt_range[ids, 0], model.jnt_range[ids, 1])
        mujoco.mj_forward(model, data)
        residual = float(np.linalg.norm(target - data.xpos[body]))
        return {'converged': residual <= tolerance, 'error_m': residual,
                'joints': dict(zip(names, map(float, data.qpos[qpos])))}

    @staticmethod
    def stereo_side_by_side_test(source, frames=10):
        """Check a single side-by-side binocular OpenCV stream."""
        if not isinstance(frames, int) or frames < 1:
            raise ValueError('frames must be a positive integer')
        import cv2
        cap = cv2.VideoCapture(source)
        try:
            if not cap.isOpened():
                raise RuntimeError(f'cannot open camera source {source!r}')
            for _ in range(frames):
                ok, image = cap.read()
                if not ok or image is None:
                    raise RuntimeError('camera frame retrieval failed')
                if len(image.shape) < 2 or image.shape[1] < 2 or image.shape[1] % 2:
                    raise ValueError('side-by-side image must have an even width')
            height, width = image.shape[:2]
            return {'frames': frames, 'combined_shape': tuple(image.shape),
                    'left_shape': (height, width // 2, *image.shape[2:]),
                    'right_shape': (height, width // 2, *image.shape[2:])}
        finally:
            cap.release()

    @staticmethod
    def stereo_test(left, right, frames=10):
        """Read frames from two configured OpenCV sources; return image dimensions."""
        if not isinstance(frames, int) or frames < 1:
            raise ValueError('frames must be a positive integer')
        import cv2
        captures = []
        try:
            for source in (left, right):
                cap = cv2.VideoCapture(source)
                captures.append(cap)
                if not cap.isOpened():
                    raise RuntimeError(f'cannot open camera source {source!r}')
            sizes = None
            for _ in range(frames):
                # Grab both before decoding to reduce sequential acquisition skew.
                if not all(cap.grab() for cap in captures):
                    raise RuntimeError('camera frame grab failed')
                images = [cap.retrieve() for cap in captures]
                if not all(ok and frame is not None for ok, frame in images):
                    raise RuntimeError('camera frame retrieval failed')
                sizes = [tuple(frame.shape) for _, frame in images]
            return {'frames': frames, 'left_shape': sizes[0], 'right_shape': sizes[1]}
        finally:
            for cap in captures:
                cap.release()

    @staticmethod
    def gripper_test(adapter):
        """Read gripper status through an explicitly supplied hardware adapter."""
        if not callable(getattr(adapter, 'read_state', None)):
            raise TypeError('gripper adapter must provide read_state()')
        return adapter.read_state()
