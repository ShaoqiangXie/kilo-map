#!/usr/bin/env python3
"""Reproduce a two-plane / one-NDT teaching example with kilo-map equations.

Run: python3 src/kilo-map/doc/examples/frame_update_numeric.py

Requires NumPy. This is a numerical explanation, not a rosbag replay. The
matching features and the covariance at the start of the lidar update are
chosen inputs. No voxel search or IMU measurement update is simulated.
Point noise, whitening, robust weights, the 24-state Kalman update, boxplus,
backpropagation, and the iterated update follow the current source equations.
"""

import numpy as np


def skew(v):
    x, y, z = v
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])


def exp_so3(v):
    angle = np.linalg.norm(v)
    cross = skew(v)
    if angle < 1e-10:
        return np.eye(3) + cross + 0.5 * cross @ cross
    return (np.eye(3) + np.sin(angle) / angle * cross
            + (1.0 - np.cos(angle)) / angle**2 * cross @ cross)


def log_so3(rot):
    cosine = np.clip((np.trace(rot) - 1.0) / 2.0, -1.0, 1.0)
    angle = np.arccos(cosine)
    vee = np.array([rot[2, 1] - rot[1, 2],
                    rot[0, 2] - rot[2, 0],
                    rot[1, 0] - rot[0, 1]])
    return 0.5 * vee if angle < 1e-8 else angle / (2.0 * np.sin(angle)) * vee


def point_cov(point):
    # calculatePointMeasureCov: dept_err=0.04 m, beam_err=0.1 degree.
    distance = np.linalg.norm(point)
    direction = point / distance
    radial = np.outer(direction, direction)
    return (0.04**2 * radial
            + distance**2 * np.deg2rad(0.1)**2 * (np.eye(3) - radial))


def regularize_ndt(cov):
    sym = 0.5 * (cov + cov.T) + 1e-6 * np.eye(3)
    values, vectors = np.linalg.eigh(sym)
    values = np.maximum(values, 1e-6)
    floor = max(1e-6, values.max() / 1000.0)
    return (vectors * np.maximum(values, floor)) @ vectors.T


def assemble(rot, pos, body, point_covs, plane_centers, plane_covs, map_ndt_cov, p2p_floor):
    rows, innovations, variances, errors, obs_covs = [], [], [], [], []
    normals = [np.array([1.0, 0.0, 0.0]), np.array([0.0, 1.0, 0.0])]
    world = (rot @ body.T).T + pos
    for i, normal in enumerate(normals):
        error = normal @ (world[i] - plane_centers[i])
        variance = (plane_covs[i]
                    + normal @ rot @ point_covs[i] @ rot.T @ normal + p2p_floor)
        jacobian = normal @ np.hstack([-rot @ skew(body[i]), np.eye(3)])
        z = -error / np.sqrt(variance)
        h = jacobian / np.sqrt(variance)
        weight = 1.0 / (1.0 + z**2 / 3.0**2)
        rows.append(h)
        innovations.append(z)
        variances.append(1.0 / max(weight, 1e-6))
        errors.append(error)
        obs_covs.append(variance)

    error = world[2] - np.array([0.13, 0.19, 2.32])
    assert error @ error < (0.5 * 0.5)**2  # NDT distance gate, voxel_size=0.5 m.
    cov = 10.0 * regularize_ndt(map_ndt_cov + rot @ point_covs[2] @ rot.T)
    cov += 0.01 * np.eye(3)
    lower = np.linalg.cholesky(cov)
    z = -np.linalg.solve(lower, error)
    h = np.linalg.solve(lower, np.hstack([-rot @ skew(body[2]), np.eye(3)]))
    weight = 1.0 / (1.0 + z @ z / 5.0**2)
    rows.extend(h)
    innovations.extend(z)
    variances.extend([1.0 / max(weight, 1e-6)] * 3)
    errors.extend(error)
    obs_covs.append(cov)
    return np.array(rows), np.array(innovations), np.array(variances), np.array(errors), obs_covs


def gain(cov, h, variances):
    # ESKF::updateByPoints, 1 < M <= 24, with only six H columns stored.
    pht = cov[:, :6] @ h.T
    innovation_cov = h @ pht[:6] + np.diag(variances)
    return np.linalg.solve(innovation_cov, pht.T).T, innovation_cov


def main():
    np.set_printoptions(precision=9, suppress=True, linewidth=130)
    previous_pos = np.array([0.09, 0.18, 0.30])
    velocity = np.array([0.10, 0.20, 0.0])
    dt = 0.1
    rot = np.eye(3)
    pos = previous_pos + velocity * dt
    # extrinsic_R=I and extrinsic_T=0 for this teaching example.
    body = np.array([[2.0, 1.0, 0.0], [1.0, 2.0, 0.0], [0.0, 0.0, 2.0]])
    point_covs = np.array([point_cov(point) for point in body])
    plane_centers = np.array([[2.14, 1.20, 0.30], [1.10, 2.18, 0.30]])
    # Normals assumed known exactly. Choose center uncertainty to make the
    # first-stage plane variances exactly 0.04 m^2 at R=I.
    plane_covs = np.array([0.03 - point_covs[0, 0, 0],
                           0.03 - point_covs[1, 1, 1]])
    # This combines the chosen cell.cov and cell.noise_sum/count. With the
    # current point covariance and jitter, initial S is exactly 0.04 I.
    map_ndt_cov = 0.002999 * np.eye(3) - point_covs[2]
    assert np.linalg.eigvalsh(map_ndt_cov).min() > 0
    # Chosen covariance after prediction; all cross-state covariances zero.
    cov = 0.01 * np.eye(24)
    cov[:3, :3] = 0.0001 * np.eye(3)

    h, z, variances, errors, obs_covs = assemble(
        rot, pos, body, point_covs, plane_centers, plane_covs, map_ndt_cov, 0.01)
    k, innovation_cov = gain(cov, h, variances)
    delta = k @ z
    print('Predicted position:', pos)
    print('Predicted world points:\n', body + pos)
    print('Point covariances:\n', point_covs)
    print('Plane uncertainty contributions:', plane_covs)
    print('Raw errors [plane A, plane B, NDT C xyz]:', errors)
    print('Plane observation variances:', obs_covs[:2])
    print('NDT observation covariance:\n', obs_covs[2])
    print('pt_h:\n', h)
    print('pt_z:', z)
    print('pt_R:', variances)
    print('H P H^T + V:\n', innovation_cov)
    print('K, first six rows:\n', k[:6])
    print('Stage 1 delta, first six entries:', delta[:6])
    rot = rot @ exp_so3(delta[:3])
    pos += delta[3:6]
    cov = cov - k @ h @ cov[:6]
    print('Stage 1 position:', pos)
    print('Stage 1 rotation:\n', rot)
    _, _, _, errors_after, _ = assemble(
        rot, pos, body, point_covs, plane_centers, plane_covs, map_ndt_cov, 0.01)
    print('Stage 1 updated geometric errors:', errors_after)

    # All three points share one time bucket: the first-stage world points
    # use the same pose, so backpropagation recovers the same body points.
    world = (rot @ body.T).T + pos
    body = (rot.T @ (world - pos).T).T
    point_covs = np.array([point_cov(point) for point in body])
    prior_rot, prior_pos = rot.copy(), pos.copy()
    print('Backpropagated body points:\n', body)
    for iteration in range(3):
        h, z, variances, _, _ = assemble(
            rot, pos, body, point_covs, plane_centers, plane_covs, map_ndt_cov, 0.001)
        k, _ = gain(cov, h, variances)
        delta_prior = np.zeros(24)
        delta_prior[:3] = log_so3(rot.T @ prior_rot)
        delta_prior[3:6] = prior_pos - pos
        delta = k @ z if iteration == 0 else k @ z + delta_prior - k @ h @ delta_prior[:6]
        rot = rot @ exp_so3(delta[:3])
        pos += delta[3:6]
        converged = np.linalg.norm(delta[:3]) * 57.3 < 0.1 and np.linalg.norm(delta[3:6]) * 100 < 0.1
        if converged or iteration == 2:
            cov = cov - k @ h @ cov[:6]
        print(f'Stage 2 iteration {iteration + 1}: delta_pose={delta[:6]}, pos={pos}, converged={converged}')
        if converged:
            break
    print('Final world points:\n', (rot @ body.T).T + pos)
    displacement = pos - previous_pos
    print('Final frame displacement:', displacement)
    print('Final frame displacement length:', np.linalg.norm(displacement))
    assert np.all(np.isfinite(pos))
    assert np.linalg.eigvalsh(0.5 * (cov + cov.T)).min() > 0


if __name__ == '__main__':
    main()
