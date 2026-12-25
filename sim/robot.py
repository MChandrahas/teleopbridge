"""Simulated robot: a Franka arm, five groceries, a tote and two cameras in MuJoCo.

This class is the robot backend. A real arm would replace it by offering the same
methods: step(vel, yaw_rate, gripper), pose(), gripper_opening(), items_packed(), reset().
"""

import threading
from pathlib import Path

import mujoco
import numpy as np

PANDA_XML = Path(__file__).parent.parent / "third_party/franka_emika_panda/panda.xml"

DT = 0.02  # one control cycle, 50 Hz
HOME = np.array([0, 0, 0, -1.57079, 0, 1.57079, 0.7853])  # fingers open left to right
GRIPPER_MAX = 0.08  # metres between open fingers

# Where the fingertips may go, in metres from the arm's base. z=0 is the table top.
WORKSPACE_LOW = np.array([0.30, -0.35, 0.012])
WORKSPACE_HIGH = np.array([0.68, 0.40, 0.55])
YAW_LIMIT = 1.5
MAX_LEAD = 0.007  # how far the target may run ahead of a blocked arm: this sets how hard it presses
MAX_JOINT_SPEED = 2.0  # rad/s, just under the real Franka's slowest joint limit

TOTE_POS = np.array([0.50, 0.27])
TOTE_HALF = np.array([0.15, 0.10])  # inside half-size
TOTE_HEIGHT = 0.10

BOX, CYLINDER = mujoco.mjtGeom.mjGEOM_BOX, mujoco.mjtGeom.mjGEOM_CYLINDER
# name, shape, half-sizes, (x, y), colour. All are narrower than the open gripper along y.
ITEMS = [
    ("cereal", BOX, [0.045, 0.022, 0.065], (0.58, -0.05), [0.95, 0.65, 0.10, 1]),
    ("soup_can", CYLINDER, [0.030, 0.050, 0], (0.42, -0.05), [0.80, 0.10, 0.10, 1]),
    ("milk", BOX, [0.030, 0.030, 0.060], (0.58, -0.18), [0.85, 0.92, 1.00, 1]),
    ("tea", BOX, [0.040, 0.025, 0.030], (0.42, -0.18), [0.15, 0.55, 0.25, 1]),
    ("jam_jar", CYLINDER, [0.028, 0.040, 0], (0.50, -0.29), [0.50, 0.10, 0.45, 1]),
]


def _camera_quat(forward, up):
    """MuJoCo cameras look along their own -z, with +y up."""
    z = -np.asarray(forward, float) / np.linalg.norm(forward)
    x = np.cross(up, z)
    x /= np.linalg.norm(x)
    quat = np.empty(4)
    mujoco.mju_mat2Quat(quat, np.column_stack([x, np.cross(z, x), z]).flatten())
    return quat


def build_model() -> mujoco.MjModel:
    spec = mujoco.MjSpec.from_file(str(PANDA_XML))
    for key in list(spec.keys):  # its size is wrong once the groceries are added
        spec.delete(key)
    for body in spec.bodies[1:]:
        body.gravcomp = 1  # a real Franka cancels its own weight too

    # The stock model squeezes a grocery with about 3 N and drops it. A real Franka holds about 70 N.
    grip = spec.actuator("actuator8")
    grip.gainprm[0] *= 10
    grip.biasprm[1:3] *= 10
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC  # with impratio, stops held items creeping
    spec.option.impratio = 10

    hand = spec.body("hand")
    hand.add_site(name="tcp", pos=[0, 0, 0.1034], group=4)  # group 4 is not drawn
    hand.add_camera(name="wrist", pos=[0.10, 0, 0.02], quat=_camera_quat([-0.45, 0, 1], [1, 0, 0]), fovy=75)

    world = spec.worldbody
    world.add_light(pos=[0.5, 0, 2.0], dir=[0, 0, -1], diffuse=[0.7, 0.7, 0.7])
    world.add_light(pos=[1.5, -1.0, 1.5], dir=[-1, 1, -1.2], diffuse=[0.3, 0.3, 0.3], castshadow=False)
    # In front of the arm looking back, so the arm hides little. Forward is up on screen, left is left.
    world.add_camera(name="overhead", pos=[1.00, 0.02, 1.05], quat=_camera_quat([-0.45, 0, -1.0], [1, 0, 0]), fovy=50)
    world.add_geom(name="table", type=BOX, size=[0.6, 0.6, 0.02], pos=[0.45, 0, -0.02], rgba=[0.55, 0.45, 0.35, 1])

    tote = world.add_body(name="tote", pos=[*TOTE_POS, 0])
    (hx, hy), h, t = TOTE_HALF, TOTE_HEIGHT / 2, 0.005
    for size, pos in [
        ([hx, hy, t / 2], [0, 0, t / 2]),
        ([t, hy + 2 * t, h], [hx + t, 0, h]),
        ([t, hy + 2 * t, h], [-hx - t, 0, h]),
        ([hx, t, h], [0, hy + t, h]),
        ([hx, t, h], [0, -hy - t, h]),
    ]:
        tote.add_geom(type=BOX, size=size, pos=pos, rgba=[0.15, 0.35, 0.75, 1])

    for name, shape, size, (x, y), rgba in ITEMS:
        half_height = size[1] if shape == CYLINDER else size[2]
        body = world.add_body(name=name, pos=[x, y, half_height + 0.001])
        body.add_freejoint()
        body.add_geom(type=shape, size=size, rgba=rgba, mass=0.2, condim=4, friction=[1.0, 0.02, 0.001])
    return spec.compile()


class SimRobot:
    def __init__(self):
        self.model = build_model()
        self.data = mujoco.MjData(self.model)
        self._ik = mujoco.MjData(self.model)  # a copy used only to solve joint angles
        self.lock = threading.Lock()  # guards self.data against the camera thread
        self._tcp = self.model.site("tcp").id
        self._fingers = {self.model.body(n).id for n in ("left_finger", "right_finger")}
        self._items = [self.model.body(item[0]).id for item in ITEMS]
        self._substeps = round(DT / self.model.opt.timestep)
        gain, bias = self.model.actuator_gainprm[:7, 0], self.model.actuator_biasprm[:7, 2]
        self._lag = -bias / gain  # seconds the arm's own servos trail a moving target
        self.reset()

    def reset(self):
        with self.lock:
            mujoco.mj_resetData(self.model, self.data)
            self.data.qpos[:7] = self.data.ctrl[:7] = HOME
            self.data.qpos[7:9] = GRIPPER_MAX / 2
            self.data.ctrl[7] = 255
            mujoco.mj_forward(self.model, self.data)
            self._q = HOME.copy()
            self._target = self.data.site_xpos[self._tcp].copy()
            self._yaw = 0.0
            self._moving = False
            self._home_rot = self.data.site_xmat[self._tcp].reshape(3, 3).copy()

    def step(self, vel, yaw_rate: float, gripper: str):
        """Advance one 20 ms cycle. Zero velocity means hold position."""
        vel = np.asarray(vel, float)
        with self.lock:
            q_old = self._q
            if vel.any() or yaw_rate:
                # Blocked: stop pushing harder on that axis. The target must not follow the arm
                # instead, or pressing on something round would let it slide away sideways.
                lead = self._target - self.data.site_xpos[self._tcp]
                blocked = (np.abs(lead) > MAX_LEAD) & (lead * vel > 0)
                target = np.clip(self._target + np.where(blocked, 0, vel) * DT, WORKSPACE_LOW, WORKSPACE_HIGH)
                yaw = float(np.clip(self._yaw + yaw_rate * DT, -YAW_LIMIT, YAW_LIMIT))
                q = self._solve_ik(q_old, target, yaw)
                if q is not None:  # None: out of reach, so stay put
                    self._q, self._yaw = q, yaw
                    self._target = self._ik.site_xpos[self._tcp].copy()
                self._moving = True
            if gripper != "hold":
                self.data.ctrl[7] = 255 if gripper == "open" else 0
            lead_angle = (self._q - q_old) / DT * self._lag
            for i in range(1, self._substeps + 1):
                q = q_old + (self._q - q_old) * i / self._substeps
                self.data.ctrl[:7] = q + lead_angle
                mujoco.mj_step(self.model, self.data)
            if self._moving and not (vel.any() or yaw_rate):
                # Hold where the arm came to rest, instead of creeping back over the last millimetre.
                self._q = self.data.qpos[:7].copy()
                self._target = self.data.site_xpos[self._tcp].copy()
                self._moving = False

    def _solve_ik(self, q_old, target, yaw):
        """Joint angles that put the fingertips at the target, pointing down (damped least squares).

        Returns None if there is no solution: near the edge of its reach the solver can diverge,
        and following it would fling the arm. A solution too far away for one cycle is approached
        at the joint speed limit. self._ik is left at the returned angles.
        """
        c, s = np.cos(yaw), np.sin(yaw)
        rot = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ self._home_rot
        q = q_old.copy()
        jac, err, quat = np.zeros((6, self.model.nv)), np.empty(6), np.empty(4)
        for remaining in range(4, -1, -1):
            self._ik.qpos[:7] = q
            mujoco.mj_kinematics(self.model, self._ik)
            mujoco.mj_comPos(self.model, self._ik)
            err[:3] = target - self._ik.site_xpos[self._tcp]
            mujoco.mju_mat2Quat(quat, (rot @ self._ik.site_xmat[self._tcp].reshape(3, 3).T).flatten())
            mujoco.mju_quat2Vel(err[3:], quat, 1.0)
            if remaining == 0:
                break
            mujoco.mj_jacSite(self.model, self._ik, jac[:3], jac[3:], self._tcp)
            j = jac[:, :7]
            pinv = j.T @ np.linalg.inv(j @ j.T + 1e-4 * np.eye(6))
            q += pinv @ err + (np.eye(7) - pinv @ j) @ (0.02 * (HOME - q))
            q = np.clip(q, self.model.jnt_range[:7, 0], self.model.jnt_range[:7, 1])
        solved = np.linalg.norm(err[:3]) < 0.003 and np.linalg.norm(err[3:]) < 0.02
        if not solved:
            return None
        too_fast = np.abs(q - q_old).max() / (MAX_JOINT_SPEED * DT)
        if too_fast > 1:
            q = q_old + (q - q_old) / too_fast
            self._ik.qpos[:7] = q
            mujoco.mj_kinematics(self.model, self._ik)
        return q

    def pose(self):
        """Fingertip x, y, z in metres and yaw in radians."""
        rot = self.data.site_xmat[self._tcp].reshape(3, 3) @ self._home_rot.T
        return [*map(float, self.data.site_xpos[self._tcp]), float(np.arctan2(rot[1, 0], rot[0, 0]))]

    def gripper_opening(self) -> float:
        """0 is closed, 1 is fully open."""
        return float(np.clip(self.data.qpos[7:9].sum() / GRIPPER_MAX, 0, 1))

    def items_packed(self) -> int:
        """Items lying still inside the tote and not held by the gripper."""
        held = set()
        for g1, g2 in self.data.contact.geom:
            pair = {int(self.model.geom_bodyid[g1]), int(self.model.geom_bodyid[g2])}
            if pair & self._fingers:
                held |= pair
        packed = 0
        for body in self._items:
            pos, speed = self.data.xpos[body], np.linalg.norm(self.data.cvel[body][3:])
            inside = (np.abs(pos[:2] - TOTE_POS) < TOTE_HALF).all() and pos[2] < TOTE_HEIGHT
            packed += bool(inside and speed < 0.05 and body not in held)
        return packed
