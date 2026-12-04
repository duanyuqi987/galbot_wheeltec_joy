"""Local calibrated FK and small, seeded IK without native numerical libraries."""

import math
from typing import NamedTuple
from xml.etree import ElementTree as ET


MODEL_PATH = ("/data/galbot/config/galbot_description/galbot_g_series_description/"
              "galbot_g1_cali_user.urdf")
SIDES = ("left_arm", "right_arm")
ARM_NAMES = {side: tuple(f"{side}_joint{i}" for i in range(1, 8)) for side in SIDES}
LEG_NAMES = tuple(f"leg_joint{i}" for i in range(1, 6))
BODY_NAMES = frozenset(LEG_NAMES + ("head_joint1", "head_joint2")
                       + ARM_NAMES["left_arm"] + ARM_NAMES["right_arm"])
ZERO = (0.0, 0.0, 0.0)
IDENTITY = (0.0, 0.0, 0.0, 1.0)
MAX_STEP = 0.02
MAX_ITERATIONS = 8
BACKTRACK_FACTORS = (1.0, 0.5, 0.25)
ROTATION_WEIGHT = 0.25
SEED_WEIGHT = 0.001
DAMPING_SQUARED = 1e-7
POSITION_RESOLUTION_M = 1e-6
ROTATION_RESOLUTION_RAD = math.radians(0.001)
POSITION_ERROR_M = 0.00005
ROTATION_ERROR_RAD = math.radians(0.02)


class _Joint(NamedTuple):
    """Precompiled parent-to-joint transform and coordinate indices."""

    xyz: tuple
    quaternion: tuple
    axis: tuple
    kind: str
    body_index: int
    arm_index: int


def _finite_vector(values, size, description):
    """Convert a vector of the specified length to finite floats."""
    try:
        vector = tuple(map(float, values))
    except (TypeError, ValueError, OverflowError) as error:
        raise ValueError(f"{description}必须为 {size} 个有限数值") from error
    if len(vector) != size or not all(map(math.isfinite, vector)):
        raise ValueError(f"{description}必须为 {size} 个有限数值")
    return vector


def _cross(a, b):
    """Return the 3D cross product of two vectors."""
    x, y, z = a
    u, v, w = b
    return y * w - z * v, z * u - x * w, x * v - y * u


def _multiply(a, b):
    """Compose xyzw quaternions, applying b before a."""
    x, y, z, w = a
    u, v, r, s = b
    return (w * u + x * s + y * r - z * v, w * v - x * r + y * s + z * u,
            w * r + x * v - y * u + z * s, w * s - x * u - y * v - z * r)


def _rotate(quaternion, vector):
    """Rotate a 3D vector using a unit xyzw quaternion."""
    imaginary = quaternion[:3]
    u, v, w = _cross(imaginary, vector)
    x, y, z = _cross(imaginary, (u, v, w))
    scalar = quaternion[3]
    return (vector[0] + 2 * (scalar * u + x), vector[1] + 2 * (scalar * v + y),
            vector[2] + 2 * (scalar * w + z))


def _axis_angle(axis, angle):
    """Convert a normalized URDF rotation axis and angle to xyzw."""
    sine = math.sin(angle / 2)
    return (axis[0] * sine, axis[1] * sine, axis[2] * sine, math.cos(angle / 2))


def _origin_rotation(rpy):
    """Convert URDF fixed-axis roll, pitch, yaw to a quaternion."""
    roll, pitch, yaw = rpy
    return _multiply(_axis_angle((0, 0, 1), yaw),
                     _multiply(_axis_angle((0, 1, 0), pitch), _axis_angle((1, 0, 0), roll)))


def _rotation_error(actual, desired):
    """Return the shortest world-frame rotation vector of actual × desired inverse."""
    error = _multiply(actual, (-desired[0], -desired[1], -desired[2], desired[3]))
    sine = math.hypot(*error[:3])
    scale = 2 * math.atan2(sine, abs(error[3])) / sine if sine else 2.0
    if error[3] < 0:
        scale = -scale
    return tuple(scale * value for value in error[:3])


def _triplet(element, name, attribute, default):
    """Read a URDF origin or axis triplet, using its standard default when absent."""
    child = element.find(name)
    values = default if child is None else child.get(attribute, default)
    return _finite_vector(values.split(), 3, f"URDF {element.get('name')} {name}.{attribute}")


def _joints_by_child(root):
    """Index a URDF tree, rejecting duplicate or orphaned joint references."""
    if root.tag != "robot":
        raise ValueError("标定 URDF 没有 robot 根节点")
    link_names = tuple(link.get("name") for link in root.findall("link"))
    links = set(link_names)
    if None in links or len(links) != len(link_names) or "base_link" not in links:
        raise ValueError("标定 URDF 的 link 列表无效")
    by_child = {}
    names = set()
    for joint in root.findall("joint"):
        name = joint.get("name")
        parent = joint.find("parent")
        child = joint.find("child")
        parent_name = parent.get("link") if parent is not None else None
        child_name = child.get("link") if child is not None else None
        if (not name or name in names or parent_name not in links or child_name not in links
                or child_name in by_child):
            raise ValueError(f"标定 URDF 关节缺少唯一有效的连接 {name}")
        by_child[child_name] = parent_name, joint
        names.add(name)
    return by_child


def _joint_transform(element, indices, arm_indices):
    """Compile one supported chain joint without reading any robot state."""
    name = element.get("name")
    kind = element.get("type")
    if kind not in ("fixed", "revolute", "continuous", "prismatic"):
        raise ValueError(f"标定 URDF 链包含不支持的关节类型 {name} {kind}")
    if element.find("mimic") is not None:
        raise ValueError(f"标定 URDF 链包含 mimic 关节 {name}")
    xyz = _triplet(element, "origin", "xyz", "0 0 0")
    orientation = _origin_rotation(_triplet(element, "origin", "rpy", "0 0 0"))
    if kind == "fixed":
        return _Joint(xyz, orientation, ZERO, kind, -1, -1)
    if name not in arm_indices and name not in LEG_NAMES:
        raise ValueError(f"标定 URDF 链引用意外的活动关节 {name}")
    axis = _triplet(element, "axis", "xyz", "1 0 0")
    length = math.hypot(*axis)
    if not length or not math.isfinite(length):
        raise ValueError(f"标定 URDF 关节轴无效 {name}")
    return _Joint(xyz, orientation, tuple(value / length for value in axis), kind,
                  indices[name], arm_indices.get(name, -1))


def _compile_chain(side, by_child, indices):
    """Build the base-to-mount chain and split off its fixed-feedback prefix."""
    link = f"{side}_end_effector_mount_link"
    seen = set()
    chain = []
    arm_indices = {name: index for index, name in enumerate(ARM_NAMES[side])}
    while link != "base_link":
        if link in seen or link not in by_child:
            raise ValueError(f"标定 URDF 中 {side} 的末端链无法回溯到 base_link")
        seen.add(link)
        link, element = by_child[link]
        chain.append(_joint_transform(element, indices, arm_indices))
    chain.reverse()
    active = [joint.arm_index for joint in chain if joint.arm_index >= 0]
    if active != list(range(7)):
        raise ValueError(f"标定 URDF 中 {side} 的七个活动关节或顺序不完整")
    first = next(index for index, joint in enumerate(chain) if joint.arm_index >= 0)
    return tuple(chain[:first]), tuple(chain[first:])


def load_kinematics(joint_names, model_path=MODEL_PATH):
    """Read both calibrated mount chains using the supplied 21-axis feedback order."""
    names = tuple(joint_names)
    if len(names) != len(BODY_NAMES) or set(names) != BODY_NAMES:
        raise ValueError("标定运动学需要完整且无重复的 21 轴名称")
    indices = {name: index for index, name in enumerate(names)}
    try:
        by_child = _joints_by_child(ET.parse(model_path).getroot())
    except (OSError, ET.ParseError) as error:
        raise ValueError(f"无法读取标定 URDF {model_path}") from error
    chains = {side: _compile_chain(side, by_child, indices) for side in SIDES}
    arm_indices = {side: tuple(indices[name] for name in ARM_NAMES[side]) for side in SIDES}
    return _CalibratedKinematics(chains, arm_indices)


def _forward(chain, origin, body, arm, geometry=None):
    """Evaluate a chain and optionally collect selected joint axes and pivots in base_link."""
    position, orientation = origin
    for joint in chain:
        dx, dy, dz = _rotate(orientation, joint.xyz)
        position = (position[0] + dx, position[1] + dy, position[2] + dz)
        orientation = _multiply(orientation, joint.quaternion)
        if joint.kind == "fixed":
            continue
        selected = joint.arm_index >= 0
        value = arm[joint.arm_index] if selected else body[joint.body_index]
        if joint.kind == "prismatic" or (geometry is not None and selected):
            axis = _rotate(orientation, joint.axis)
            if geometry is not None and selected:
                geometry[joint.arm_index] = joint.kind, axis, position
        if joint.kind == "prismatic":
            position = tuple(p + value * direction for p, direction in zip(position, axis))
        else:
            orientation = _multiply(orientation, _axis_angle(joint.axis, value))
    return position, orientation


def _position_difference(actual, desired):
    """Return actual minus desired translation, both expressed in base_link."""
    return tuple(p - target for p, target in zip(actual, desired))


def _weighted_columns(position, rotation, geometry):
    """Build analytic six-row Jacobian columns for the weighted pose error."""
    theta = math.hypot(*rotation)
    coefficient = (1 / 12 if theta < 1e-3 else
                   (1 - (theta / 2) / math.tan(theta / 2)) / (theta * theta))
    columns = []
    for kind, axis, pivot in geometry:
        if kind == "prismatic":
            columns.append(axis + ZERO)
            continue
        travel = _cross(axis, _position_difference(position, pivot))
        # Inverse SO(3) left Jacobian maps the world-frame angular velocity to a log derivative.
        first = _cross(rotation, axis)
        second = _cross(rotation, first)
        angular = tuple(ROTATION_WEIGHT * (a - 0.5 * b + coefficient * c)
                        for a, b, c in zip(axis, first, second))
        columns.append(travel + angular)
    return columns


def _dot(a, b):
    """Return the inner product of two equally sized numerical vectors."""
    return sum(x * y for x, y in zip(a, b))


def _normal_step(columns, error, state, seed, bounds):
    """Solve the damped normal system, freeing other axes when one is against a bound."""
    reg = SEED_WEIGHT * SEED_WEIGHT
    gradient = [_dot(column, error) + reg * (joint - previous)
                for column, joint, previous in zip(columns, state, seed)]
    locked = [(joint <= lower and slope > 0) or (joint >= upper and slope < 0)
              for joint, slope, (lower, upper) in zip(state, gradient, bounds)]
    # A clipped unconstrained solution can stall even when the remaining axes can move.
    columns = [ZERO + ZERO if fixed else column for column, fixed in zip(columns, locked)]
    system = []
    for index, column in enumerate(columns):
        row = [_dot(column, other) for other in columns]
        row[index] += reg + DAMPING_SQUARED
        row.append(0.0 if locked[index] else -gradient[index])
        system.append(row)
    for column in range(7):
        pivot = max(range(column, 7), key=lambda row: abs(system[row][column]))
        system[column], system[pivot] = system[pivot], system[column]
        diagonal = system[column][column]
        for row in range(column + 1, 7):
            factor = system[row][column] / diagonal
            for index in range(column + 1, 8):
                system[row][index] -= factor * system[column][index]
    step = [0.0] * 7
    for column in reversed(range(7)):
        row = system[column]
        step[column] = (row[-1] - _dot(row[column + 1:7], step[column + 1:])) / row[column]
    return step


def _pose_residual(position, orientation, target):
    """Return translation in metres and relative rotation in radians for a pose."""
    return _position_difference(position, target[:3]), _rotation_error(orientation, target[3:])


def _cost(residual, state, seed):
    """Measure the weighted Cartesian error and soft distance from measured joints."""
    linear, angular = residual
    displacement = _position_difference(state, seed)
    return (_dot(linear, linear) + ROTATION_WEIGHT ** 2 * _dot(angular, angular)
            + SEED_WEIGHT ** 2 * _dot(displacement, displacement))


def _bounds(limits, seed, max_step):
    """Intersect the hard limits and per-frame step, requiring a valid measured seed."""
    if len(limits) != 7 or not math.isfinite(max_step) or not 0 < max_step <= MAX_STEP:
        raise ValueError("逆解需要七轴物理限位及不超过 0.02 rad 的有效单轴步长")
    # Round inside the step so subtraction at a nonzero seed cannot add one ulp.
    margin = max_step * (1 - 1e-12)
    bounds = []
    for value, limit in zip(seed, limits):
        lower, upper = _finite_vector(limit, 2, "逆解轴限位")
        if lower >= upper or not lower <= value <= upper:
            raise ValueError("逆解实测种子超出轴限位或限位无效")
        bounds.append((max(lower, value - margin), min(upper, value + margin)))
    return bounds


def _error_allowance(request, resolution, ceiling):
    """Require most of each requested component, within a small absolute error."""
    return min(ceiling, max(resolution, request * 0.1)) if request > resolution else ceiling


def _bounded_minimize(evaluate, seed_residual, seed, bounds, verify_current):
    """Run a finite projected Gauss–Newton search with cancellation before each trial."""
    state = seed
    residual = seed_residual
    value = _cost(residual, state, seed)
    for _ in range(MAX_ITERATIONS):
        verify_current()
        residual, columns = evaluate(state, True)
        error = residual[0] + tuple(ROTATION_WEIGHT * angle for angle in residual[1])
        step = _normal_step(columns, error, state, seed, bounds)
        for factor in BACKTRACK_FACTORS:
            trial = tuple(min(upper, max(lower, joint + factor * delta))
                          for joint, delta, (lower, upper) in zip(state, step, bounds))
            if trial == state:
                return state, residual
            verify_current()
            trial_residual, _ = evaluate(trial, False)
            trial_cost = _cost(trial_residual, trial, seed)
            if value - trial_cost > max(1e-24, value * 1e-8):
                state, residual, value = trial, trial_residual, trial_cost
                break
        else:
            break
    return state, residual


class _CalibratedKinematics:
    """Evaluate the two calibrated mount chains with read-only feedback snapshots."""

    def __init__(self, chains, indices):
        """Keep parsed, immutable chain segments and named snapshot indices."""
        self._chains = chains
        self._indices = indices

    def _with_body(self, side, whole_body):
        """Evaluate the part of a chain shared by every trial in this snapshot."""
        if side not in self._chains:
            raise ValueError(f"未知标定手臂 {side}")
        body = _finite_vector(whole_body, len(BODY_NAMES), "全身关节快照")
        prefix, chain = self._chains[side]
        return body, chain, _forward(prefix, (ZERO, IDENTITY), body, ())

    def pose(self, side, whole_body, joints):
        """Return mount xyz and unit xyzw for the seven supplied joints in base_link."""
        body, chain, origin = self._with_body(side, whole_body)
        arm = _finite_vector(joints, 7, "选中手臂关节")
        position, orientation = _forward(chain, origin, body, arm)
        length = math.hypot(*orientation)
        return position + tuple(value / length for value in orientation)

    def solve(self, side, whole_body, desired, limits, max_step, verify_current):
        """Find a nearby bounded seven-axis solution, or return None for no usable step."""
        verify_current()
        body, chain, origin = self._with_body(side, whole_body)
        seed = tuple(body[index] for index in self._indices[side])
        bounds = _bounds(limits, seed, max_step)
        target = _finite_vector(desired, 7, "逆解目标位姿")
        length = math.hypot(*target[3:])
        if not 0.99 <= length <= 1.01:
            raise ValueError("逆解目标姿态需要单位四元数")
        target = target[:3] + tuple(value / length for value in target[3:])

        def evaluate(state, with_jacobian):
            """Evaluate pose error and optional Jacobian on the same body snapshot."""
            geometry = [None] * 7 if with_jacobian else None
            xyz, orientation = _forward(chain, origin, body, state, geometry)
            residual = _pose_residual(xyz, orientation, target)
            return residual, _weighted_columns(xyz, residual[1], geometry) if with_jacobian else None

        residual, _ = evaluate(seed, False)
        position_request, rotation_request = (math.hypot(*part) for part in residual)
        if position_request <= POSITION_RESOLUTION_M and rotation_request <= ROTATION_RESOLUTION_RAD:
            return None
        state, residual = _bounded_minimize(evaluate, residual, seed, bounds, verify_current)
        verify_current()
        position_error = _error_allowance(position_request, POSITION_RESOLUTION_M, POSITION_ERROR_M)
        rotation_error = _error_allowance(rotation_request, ROTATION_RESOLUTION_RAD, ROTATION_ERROR_RAD)
        if (state != seed and math.hypot(*residual[0]) <= position_error
                and math.hypot(*residual[1]) <= rotation_error
                and all(lower <= joint <= upper and abs(joint - previous) <= max_step
                        for joint, previous, (lower, upper) in zip(state, seed, bounds))):
            return state
        return None
