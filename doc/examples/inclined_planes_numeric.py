#!/usr/bin/env python3
"""Three general 3D LiDAR points, two inclined planes, and one NDT match.

Run from the workspace root:
  PYTHONDONTWRITEBYTECODE=1 python3 src/kilo-map/doc/examples/inclined_planes_numeric.py
  .../inclined_planes_numeric.py --json /tmp/inclined_planes_result.json

The prior state and historical map features are teaching inputs. Inertial
prediction, covariance propagation, lidar noise, matching gates, whitening,
robust weighting, full 24-state updates, and stage-two iterations use the
equations in the current kilo-map source. ROS buffering, IMU measurement
updates, voxel lookup, and fitting historical features are outside this example.
All three current points share one time bucket to expose a single 5x6 H.
"""

import argparse
from dataclasses import dataclass
import json
from pathlib import Path

import numpy as np

from frame_update_numeric import exp_so3, gain, log_so3, point_cov, regularize_ndt, skew


@dataclass
class State:
    rot: np.ndarray
    values: np.ndarray

    @property
    def pos(self):
        return self.values[3:6]

    def copy(self):
        return State(self.rot.copy(), self.values.copy())

    def plus(self, delta):
        updated = self.copy()
        updated.rot = self.rot @ exp_so3(delta[:3])
        updated.values[3:] += delta[3:]
        return updated

    def minus(self, other):
        delta = self.values - other.values
        delta[:3] = log_so3(other.rot.T @ self.rot)
        return delta


def rpy_rotation(degrees):
    roll, pitch, yaw = np.deg2rad(degrees)
    return (exp_so3(np.array([0., 0., yaw]))
            @ exp_so3(np.array([0., pitch, 0.]))
            @ exp_so3(np.array([roll, 0., 0.])))


def rotation_rpy(rot):
    return np.rad2deg([np.arctan2(rot[2, 1], rot[2, 2]),
                       np.arcsin(np.clip(-rot[2, 0], -1., 1.)),
                       np.arctan2(rot[1, 0], rot[0, 0])])


def predict(state, covariance, dt):
    acc, omega = state.values[18:21], state.values[21:24]
    f = np.eye(24)
    f[:3, :3] = exp_so3(-dt * omega)
    f[:3, 21:24] = dt * np.eye(3)
    f[3:6, 6:9] = dt * np.eye(3)
    f[6:9, :3] = -dt * state.rot @ skew(acc)
    f[6:9, 15:18] = dt * np.eye(3)
    f[6:9, 18:21] = dt * state.rot
    q = np.zeros((24, 24))
    for start, strength in [(6, 20.), (9, .001), (12, .001), (18, 500.), (21, 1000.)]:
        q[start:start + 3, start:start + 3] = strength * np.eye(3)
    delta = np.zeros(24)
    delta[:3] = dt * omega
    delta[3:6] = dt * state.values[6:9]
    delta[6:9] = dt * (state.rot @ acc + state.values[15:18])
    return state.plus(delta), f @ covariance @ f.T + dt**2 * q, f, q


def make_inputs():
    previous = State(rpy_rotation([5., -3., 8.]), np.zeros(24))
    previous.values[3:6] = [.25, -.15, .40]
    previous.values[6:9] = [.30, .20, -.10]
    previous.values[15:18] = [0., 0., -9.81]
    previous.values[18:21] = -previous.rot.T @ previous.values[15:18]
    previous.values[21:24] = [.10, -.08, .12]
    p0 = np.diag(np.repeat([.0004, .01, .01, 1e-6, 1e-6, .0001, .01, .0004], 3))
    predicted, covariance, f, q = predict(previous, p0, .1)
    ext_rot = rpy_rotation([1., -2., 3.])
    ext_pos = np.array([-.011, -.02329, .04412])
    lidar = np.array([[2., 1., .5], [-1., 2., 1.5], [.8, -1.2, 2.2]])
    body = (ext_rot @ lidar.T).T + ext_pos
    body_cov = np.array([ext_rot @ point_cov(p) @ ext_rot.T for p in lidar])
    world = (predicted.rot @ body.T).T + predicted.pos
    normals = np.array([[1., 2., 2.], [-2., 1., 2.]]) / 3.
    differences = np.array([[.02, -.03, -.04], [.02, .03, .05]])
    centers = world[:2] - differences
    cov_nq = []
    center_cov = np.array([[.0009, .0001, -.00006],
                           [.0001, .0016, .00008],
                           [-.00006, .00008, .0012]])
    for i, normal in enumerate(normals):
        joint = np.zeros((6, 6))
        joint[:3, :3] = (5e-5 + i * 3e-5) * (np.eye(3) - np.outer(normal, normal))
        joint[3:, 3:] = (1. + .2 * i) * center_cov
        cov_nq.append(joint)
    ndt = {
        'mean': world[2] + [.03, -.02, .04],
        'cov': np.array([[.002, .0003, -.0002], [.0003, .0015, .00025], [-.0002, .00025, .0025]]),
        'noise_average': np.array([[.0003, .00004, .00002], [.00004, .0004, -.00003], [.00002, -.00003, .00025]]),
        'count': 20,
    }
    return dict(previous=previous, p0=p0, predicted=predicted, covariance=covariance,
                f=f, q=q, ext_rot=ext_rot, ext_pos=ext_pos, lidar=lidar, body=body,
                body_cov=body_cov, world=world, normals=normals, centers=centers,
                cov_nq=np.array(cov_nq), ndt=ndt)


def assemble(state, covariance, body, body_cov, inputs, plane_floor):
    world = (state.rot @ body.T).T + state.pos
    jacobians = np.array([np.hstack([-state.rot @ skew(b), np.eye(3)]) for b in body])
    hs, zs, vs, plane_details = [], [], [], []
    for i in range(2):
        n = inputs['normals'][i]
        diff = world[i] - inputs['centers'][i]
        error = n @ diff
        jnq = np.r_[diff, -n]
        plane_var = jnq @ inputs['cov_nq'][i] @ jnq
        point_var = n @ state.rot @ body_cov[i] @ state.rot.T @ n
        rot_cross = state.rot @ skew(body[i])
        world_cov = (state.rot @ body_cov[i] @ state.rot.T
                     + rot_cross @ covariance[:3, :3] @ rot_cross.T + covariance[3:6, 3:6])
        gate_var = plane_var + n @ world_cov @ n
        assert error**2 <= 9. * gate_var, 'Plane association failed its 3-sigma gate.'
        variance = plane_var + point_var + plane_floor
        h = (n @ jacobians[i]) / np.sqrt(variance)
        z = -error / np.sqrt(variance)
        weight = 1. / (1. + z**2 / 9.)
        hs.append(h)
        zs.append(z)
        vs.append(1. / max(weight, 1e-6))
        plane_details.append(dict(diff=diff, error=error, plane_var=plane_var, point_var=point_var,
                                  gate_var=gate_var, variance=variance, std=np.sqrt(variance), weight=weight,
                                  raw_h=n @ jacobians[i], h=h, z=z))
    ndt = inputs['ndt']
    error = world[2] - ndt['mean']
    assert ndt['count'] >= 5 and np.linalg.norm(error) <= .25
    s0 = ndt['cov'] + ndt['noise_average'] + state.rot @ body_cov[2] @ state.rot.T
    s = 10. * regularize_ndt(s0) + .01 * np.eye(3)
    lower = np.linalg.cholesky(s)
    h = np.linalg.solve(lower, jacobians[2])
    z = -np.linalg.solve(lower, error)
    weight = 1. / (1. + z @ z / 25.)
    hs.extend(h)
    zs.extend(z)
    vs.extend([1. / max(weight, 1e-6)] * 3)
    h, z, variance_vector = np.array(hs), np.array(zs), np.array(vs)
    details = dict(world=world, planes=plane_details, ndt=dict(error=error, s0=s0, s=s,
                   lower=lower, raw_h=jacobians[2], h=h[2:], z=z[2:], weight=weight))
    return h, z, variance_vector, details


def information_gain(covariance, h, variances):
    ht_vinv = h.T / variances
    information = np.linalg.inv(covariance)
    information[:6, :6] += ht_vinv @ h
    rhs = np.zeros((24, len(variances)))
    rhs[:6] = ht_vinv
    return np.linalg.solve(information, rhs)


def state_record(state):
    return dict(rot=state.rot, pos=state.pos, rpy_degrees=rotation_rpy(state.rot), values=state.values)


def check_linearization(inputs, h, z, variances, details):
    state, body = inputs['predicted'], inputs['body']
    # Hold the association and whitening fixed, as the C++ Jacobian does.
    whitening = np.zeros((5, 5))
    for i in range(2):
        whitening[i, i] = 1. / details['planes'][i]['std']
    whitening[2:, 2:] = np.linalg.inv(details['ndt']['lower'])

    def residual(delta6):
        delta = np.r_[delta6, np.zeros(18)]
        updated = state.plus(delta)
        world = (updated.rot @ body.T).T + updated.pos
        raw = np.r_[[inputs['normals'][i] @ (world[i] - inputs['centers'][i]) for i in range(2)],
                    world[2] - inputs['ndt']['mean']]
        return whitening @ raw

    numeric = np.empty((5, 6))
    epsilon = 1e-6
    for j in range(6):
        d = np.zeros(6)
        d[j] = epsilon
        numeric[:, j] = (residual(d) - residual(-d)) / (2. * epsilon)
    error = np.max(np.abs(numeric - h))
    assert error < 1e-7
    assert np.allclose(residual(np.zeros(6)), -z)
    k_cov, _ = gain(inputs['covariance'], h, variances)
    assert np.max(np.abs(k_cov - information_gain(inputs['covariance'], h, variances))) < 1e-9
    _, singular_values, vt = np.linalg.svd(h, full_matrices=True)
    null = vt[-1]
    assert np.linalg.norm(h @ null) < 1e-10
    assert np.linalg.matrix_rank(h) == 5
    return dict(jacobian_max_error=error, rank=5, singular_values=singular_values,
                unobserved_direction=null, null_residual_norm=np.linalg.norm(h @ null))


def run():
    inputs = make_inputs()
    state, covariance = inputs['predicted'].copy(), inputs['covariance'].copy()
    body, body_cov = inputs['body'].copy(), inputs['body_cov'].copy()
    h, z, variances, details = assemble(state, covariance, body, body_cov, inputs, .01)
    checks = check_linearization(inputs, h, z, variances, details)
    k, innovation_cov = gain(covariance, h, variances)
    delta = k @ z
    covariance = covariance - k @ h @ covariance[:6]
    state = state.plus(delta)
    stage1 = dict(h=h, z=z, variances=variances, details=details, innovation_cov=innovation_cov,
                  gain=k, delta=delta, state=state_record(state), covariance=covariance.copy())
    world = (state.rot @ body.T).T + state.pos
    body = (state.rot.T @ (world - state.pos).T).T
    body_cov = np.array([point_cov(b) for b in body])  # Actual backpropagate approximation.
    prior = state.copy()
    iterations = []
    for iteration in range(3):
        h, z, variances, details = assemble(state, covariance, body, body_cov, inputs, .001)
        k = information_gain(covariance, h, variances)
        dprior = prior.minus(state)
        delta = k @ z if iteration == 0 else k @ z + dprior - k @ h @ dprior[:6]
        state = state.plus(delta)
        converged = np.linalg.norm(delta[:3]) * 57.3 < .1 and np.linalg.norm(delta[3:6]) * 100. < .1
        if converged or iteration == 2:
            covariance = covariance - k @ h @ covariance[:6]
        iterations.append(dict(h=h, z=z, variances=variances, gain=k, prior_difference=dprior,
                               delta=delta, state=state_record(state), converged=converged))
        if converged:
            break
    world = (state.rot @ body.T).T + state.pos
    lidar_prev = inputs['previous'].pos + inputs['previous'].rot @ inputs['ext_pos']
    lidar_final = state.pos + state.rot @ inputs['ext_pos']
    displacement = state.pos - inputs['previous'].pos
    lidar_displacement = lidar_final - lidar_prev
    rotation_delta = log_so3(inputs['previous'].rot.T @ state.rot)
    final_errors = np.r_[[inputs['normals'][i] @ (world[i] - inputs['centers'][i]) for i in range(2)],
                         world[2] - inputs['ndt']['mean']]
    assert np.linalg.eigvalsh(.5 * (covariance + covariance.T)).min() > 0
    assert abs(np.linalg.det(state.rot) - 1.) < 1e-10
    return dict(inputs={key: state_record(value) if isinstance(value, State) else value for key, value in inputs.items()},
                checks=checks, stage1=stage1, backprop_body=body, stage2=iterations,
                final=dict(state=state_record(state), world=world, errors=final_errors,
                           imu_displacement=displacement, imu_distance=np.linalg.norm(displacement),
                           rotation_vector=rotation_delta, rotation_angle_degrees=np.rad2deg(np.linalg.norm(rotation_delta)),
                           lidar_previous_pos=lidar_prev, lidar_pos=lidar_final,
                           lidar_displacement=lidar_displacement, lidar_distance=np.linalg.norm(lidar_displacement)))


def serializable(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, dict):
        return {key: serializable(item) for key, item in value.items()}
    if isinstance(value, list):
        return [serializable(item) for item in value]
    if isinstance(value, np.generic):
        return value.item()
    return value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--json', type=Path, help='Also save all intermediate values as JSON.')
    args = parser.parse_args()
    result = run()
    if args.json:
        args.json.write_text(json.dumps(serializable(result), indent=2), encoding='utf-8')
    np.set_printoptions(precision=9, suppress=True, linewidth=135)
    for name in ['previous', 'predicted']:
        print(name, result['inputs'][name])
    for name in ['ext_rot', 'ext_pos', 'lidar', 'body', 'world', 'normals', 'centers']:
        print(name, '\n', result['inputs'][name])
    for i, plane in enumerate(result['stage1']['details']['planes']):
        print('plane', i, plane)
    print('NDT', result['stage1']['details']['ndt'])
    for name in ['h', 'z', 'variances', 'innovation_cov', 'gain', 'delta']:
        print('stage1', name, '\n', result['stage1'][name])
    print('stage1 pose', result['stage1']['state'])
    for i, iteration in enumerate(result['stage2']):
        print('stage2', i + 1, 'delta', iteration['delta'], 'state', iteration['state'], 'converged', iteration['converged'])
    print('final', result['final'])
    print('checks', result['checks'])


if __name__ == '__main__':
    main()
