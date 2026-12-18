// 三个三维雷达点：两个倾斜平面约束 + 一个 NDT 约束。
// 独立的 C++17 / Eigen 教学例子，无需 ROS、PCL 或 Python。
//
// 在工作空间根目录配置、构建和运行：
// cmake -S src/kilo-map/doc/examples -B build/kilo_map_numeric_examples -DCMAKE_BUILD_TYPE=Release
// cmake --build build/kilo_map_numeric_examples --target inclined_planes_numeric
// ./build/kilo_map_numeric_examples/inclined_planes_numeric
// 自检：ctest --test-dir build/kilo_map_numeric_examples --output-on-failure
// 导出结果：给可执行程序增加 --json /tmp/inclined_planes_cpp.json
//
// 输入与 inclined_planes_numeric.py 相同。地图匹配特征是教学输入，
// 不执行 ROS 同步、原始 IMU 观测更新、体素搜索或历史地图拟合。
// 三个点属于同一时间桶，因此一次组装出 5x6 的 pt_h。

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <Eigen/LU>
#include <Eigen/SVD>

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace example {

constexpr int kStateDim = 24;
constexpr double kPi = 3.141592653589793238462643383279502884;
using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;
using Vec24 = Eigen::Matrix<double, kStateDim, 1>;
using Mat = Eigen::MatrixXd;
using Vec = Eigen::VectorXd;
using Cloud = std::array<Vec3, 3>;
using PointCovs = std::array<Mat3, 3>;

void require(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}

Mat3 skew(const Vec3& v) {
    Mat3 m;
    m << 0., -v.z(), v.y(), v.z(), 0., -v.x(), -v.y(), v.x(), 0.;
    return m;
}

Mat3 expSO3(const Vec3& v) {
    const double angle = v.norm();
    const Mat3 cross = skew(v);
    if (angle < 1e-10) return Mat3::Identity() + cross + 0.5 * cross * cross;
    return Mat3::Identity() + std::sin(angle) / angle * cross
           + (1. - std::cos(angle)) / (angle * angle) * cross * cross;
}

Vec3 logSO3(const Mat3& rotation) {
    const double cosine = std::clamp((rotation.trace() - 1.) / 2., -1., 1.);
    const double angle = std::acos(cosine);
    const Vec3 vee(rotation(2, 1) - rotation(1, 2), rotation(0, 2) - rotation(2, 0),
                   rotation(1, 0) - rotation(0, 1));
    if (angle < 1e-8) return 0.5 * vee;
    return angle / (2. * std::sin(angle)) * vee;
}

Mat3 rpyRotation(const Vec3& degrees) {
    const Vec3 radians = degrees * kPi / 180.;
    return expSO3(Vec3(0., 0., radians.z())) * expSO3(Vec3(0., radians.y(), 0.))
           * expSO3(Vec3(radians.x(), 0., 0.));
}

Vec3 rotationRPY(const Mat3& rotation) {
    return Vec3(std::atan2(rotation(2, 1), rotation(2, 2)),
                std::asin(std::clamp(-rotation(2, 0), -1., 1.)),
                std::atan2(rotation(1, 0), rotation(0, 0))) * 180. / kPi;
}

// 与项目 State 的字段和 24 维误差状态顺序一致。
struct State {
    Mat3 rot = Mat3::Identity();
    Vec3 pos = Vec3::Zero(), vel = Vec3::Zero();
    Vec3 ba = Vec3::Zero(), bw = Vec3::Zero(), grav = Vec3::Zero();
    Vec3 imu_a = Vec3::Zero(), imu_w = Vec3::Zero();

    State plus(const Vec24& delta) const {
        State next = *this;
        next.rot = rot * expSO3(delta.head<3>());
        next.pos += delta.segment<3>(3);
        next.vel += delta.segment<3>(6);
        next.ba += delta.segment<3>(9);
        next.bw += delta.segment<3>(12);
        next.grav += delta.segment<3>(15);
        next.imu_a += delta.segment<3>(18);
        next.imu_w += delta.segment<3>(21);
        return next;
    }

    // this - other，与项目 State::operator- 的 boxminus 约定相同。
    Vec24 minus(const State& other) const {
        Vec24 d;
        d << logSO3(other.rot.transpose() * rot), pos - other.pos, vel - other.vel,
             ba - other.ba, bw - other.bw, grav - other.grav,
             imu_a - other.imu_a, imu_w - other.imu_w;
        return d;
    }
};

Mat3 pointCovariance(const Vec3& point) {
    const double distance = point.norm();
    require(distance > 0., "Point covariance requires a nonzero point.");
    const Vec3 unit = point / distance;
    const Mat3 radial = unit * unit.transpose();
    const double angular_std = 0.1 * kPi / 180.;
    return 0.04 * 0.04 * radial + distance * distance * angular_std * angular_std
           * (Mat3::Identity() - radial);
}

Mat3 regularizeNdt(const Mat3& covariance) {
    Mat3 symmetric = 0.5 * (covariance + covariance.transpose());
    symmetric.diagonal().array() += 1e-6;
    const Eigen::SelfAdjointEigenSolver<Mat3> eigen(symmetric);
    require(eigen.info() == Eigen::Success, "NDT covariance eigendecomposition failed.");
    Vec3 values = eigen.eigenvalues().cwiseMax(1e-6);
    const double floor = std::max(1e-6, values.maxCoeff() / 1000.);
    values = values.cwiseMax(floor);
    return eigen.eigenvectors() * values.asDiagonal() * eigen.eigenvectors().transpose();
}

Cloud transform(const State& state, const Cloud& body) {
    Cloud world;
    for (int i = 0; i < 3; ++i) world[i] = state.rot * body[i] + state.pos;
    return world;
}

Mat3 cloudRows(const Cloud& cloud) {
    Mat3 rows;
    for (int i = 0; i < 3; ++i) rows.row(i) = cloud[i].transpose();
    return rows;
}

struct Prediction {
    State state;
    Mat covariance, f, q;
};

Prediction predict(const State& previous, const Mat& covariance, double dt) {
    Prediction out;
    out.f = Mat::Identity(kStateDim, kStateDim);
    out.f.block<3, 3>(0, 0) = expSO3(-dt * previous.imu_w);
    out.f.block<3, 3>(0, 21) = dt * Mat3::Identity();
    out.f.block<3, 3>(3, 6) = dt * Mat3::Identity();
    out.f.block<3, 3>(6, 0) = -dt * previous.rot * skew(previous.imu_a);
    out.f.block<3, 3>(6, 15) = dt * Mat3::Identity();
    out.f.block<3, 3>(6, 18) = dt * previous.rot;
    out.q = Mat::Zero(kStateDim, kStateDim);
    for (const auto& entry : std::array<std::pair<int, double>, 5>{
             {{6, 20.}, {9, .001}, {12, .001}, {18, 500.}, {21, 1000.}}}) {
        out.q.block<3, 3>(entry.first, entry.first) = entry.second * Mat3::Identity();
    }
    Vec24 delta = Vec24::Zero();
    delta.head<3>() = dt * previous.imu_w;
    delta.segment<3>(3) = dt * previous.vel;
    delta.segment<3>(6) = dt * (previous.rot * previous.imu_a + previous.grav);
    out.state = previous.plus(delta);
    out.covariance = out.f * covariance * out.f.transpose() + dt * dt * out.q;
    return out;
}

struct Inputs {
    State previous, predicted;
    Mat p0, covariance, f, q;
    Mat3 ext_rot;
    Vec3 ext_pos;
    Cloud lidar, body, world;
    PointCovs body_cov;
    std::array<Vec3, 2> normals, centers;
    std::array<Eigen::Matrix<double, 6, 6>, 2> cov_nq;
    Vec3 ndt_mean;
    Mat3 ndt_cov, ndt_noise_average;
    int ndt_count = 20;
};

Inputs makeInputs() {
    Inputs in;
    in.previous.rot = rpyRotation(Vec3(5., -3., 8.));
    in.previous.pos = Vec3(.25, -.15, .40);
    in.previous.vel = Vec3(.30, .20, -.10);
    in.previous.grav = Vec3(0., 0., -9.81);
    in.previous.imu_a = -in.previous.rot.transpose() * in.previous.grav;
    in.previous.imu_w = Vec3(.10, -.08, .12);
    in.p0 = Mat::Zero(kStateDim, kStateDim);
    const std::array<double, 8> blocks{{.0004, .01, .01, 1e-6, 1e-6, .0001, .01, .0004}};
    for (int i = 0; i < 8; ++i) in.p0.block<3, 3>(3 * i, 3 * i) = blocks[i] * Mat3::Identity();
    const Prediction prediction = predict(in.previous, in.p0, .1);
    in.predicted = prediction.state;
    in.covariance = prediction.covariance;
    in.f = prediction.f;
    in.q = prediction.q;
    in.ext_rot = rpyRotation(Vec3(1., -2., 3.));
    in.ext_pos = Vec3(-.011, -.02329, .04412);
    in.lidar = {{Vec3(2., 1., .5), Vec3(-1., 2., 1.5), Vec3(.8, -1.2, 2.2)}};
    for (int i = 0; i < 3; ++i) {
        in.body[i] = in.ext_rot * in.lidar[i] + in.ext_pos;
        in.body_cov[i] = in.ext_rot * pointCovariance(in.lidar[i]) * in.ext_rot.transpose();
    }
    in.world = transform(in.predicted, in.body);
    in.normals = {{Vec3(1., 2., 2.) / 3., Vec3(-2., 1., 2.) / 3.}};
    in.centers = {{in.world[0] - Vec3(.02, -.03, -.04),
                   in.world[1] - Vec3(.02, .03, .05)}};
    Mat3 center_cov;
    center_cov << .0009, .0001, -.00006, .0001, .0016, .00008, -.00006, .00008, .0012;
    for (int i = 0; i < 2; ++i) {
        in.cov_nq[i].setZero();
        in.cov_nq[i].topLeftCorner<3, 3>() =
            (5e-5 + i * 3e-5) * (Mat3::Identity() - in.normals[i] * in.normals[i].transpose());
        in.cov_nq[i].bottomRightCorner<3, 3>() = (1. + .2 * i) * center_cov;
    }
    in.ndt_mean = in.world[2] + Vec3(.03, -.02, .04);
    in.ndt_cov << .002, .0003, -.0002, .0003, .0015, .00025, -.0002, .00025, .0025;
    in.ndt_noise_average << .0003, .00004, .00002, .00004, .0004, -.00003,
                           .00002, -.00003, .00025;
    return in;
}

struct PlaneDetail {
    Vec3 diff;
    double error, plane_var, point_var, gate_var, variance, stddev, weight, z;
    Eigen::Matrix<double, 1, 6> raw_h, h;
};

struct NdtDetail {
    Vec3 error, z;
    Mat3 s0, s, lower;
    Eigen::Matrix<double, 3, 6> raw_h, h;
    double weight;
};

// 与项目 ObsShared 的激光字段同名，方便对照 KILO.cc。
struct ObsShared {
    Eigen::Matrix<double, Eigen::Dynamic, 6> pt_h;
    Vec pt_z, pt_R;
    Cloud world;
    std::array<PlaneDetail, 2> planes;
    NdtDetail ndt;
};

ObsShared assemble(const State& state, const Mat& covariance, const Cloud& body,
                   const PointCovs& body_cov, const Inputs& in, double plane_floor) {
    ObsShared obs;
    obs.pt_h.resize(5, 6);
    obs.pt_z.resize(5);
    obs.pt_R.resize(5);
    obs.world = transform(state, body);
    std::array<Eigen::Matrix<double, 3, 6>, 3> jacobians;
    for (int i = 0; i < 3; ++i) {
        jacobians[i].leftCols<3>() = -state.rot * skew(body[i]);
        jacobians[i].rightCols<3>() = Mat3::Identity();
    }

    // 两个点到平面约束：每点 1 行。
    for (int i = 0; i < 2; ++i) {
        const Vec3& n = in.normals[i];
        PlaneDetail& d = obs.planes[i];
        d.diff = obs.world[i] - in.centers[i];
        d.error = n.dot(d.diff);  // 三个坐标差沿倾斜平面法向投影。
        Eigen::Matrix<double, 1, 6> jnq;
        jnq << d.diff.transpose(), -n.transpose();
        d.plane_var = (jnq * in.cov_nq[i] * jnq.transpose())(0, 0);
        d.point_var = (n.transpose() * state.rot * body_cov[i] * state.rot.transpose() * n)(0, 0);
        const Mat3 rot_cross = state.rot * skew(body[i]);
        const Mat3 world_cov = state.rot * body_cov[i] * state.rot.transpose()
            + rot_cross * covariance.topLeftCorner<3, 3>() * rot_cross.transpose()
            + covariance.block<3, 3>(3, 3);
        d.gate_var = d.plane_var + n.dot(world_cov * n);
        require(d.error * d.error <= 9. * d.gate_var, "Plane 3-sigma gate failed.");
        d.variance = d.plane_var + d.point_var + plane_floor;
        d.stddev = std::sqrt(d.variance);
        d.raw_h = n.transpose() * jacobians[i];
        d.h = d.raw_h / d.stddev;
        d.z = -d.error / d.stddev;
        d.weight = 1. / (1. + d.z * d.z / 9.);
        obs.pt_h.row(i) = d.h;
        obs.pt_z(i) = d.z;
        obs.pt_R(i) = 1. / std::max(d.weight, 1e-6);
    }

    // 一个 NDT 匹配：三维残差，一次填写第 3、4、5 行。
    NdtDetail& d = obs.ndt;
    d.error = obs.world[2] - in.ndt_mean;
    require(in.ndt_count >= 5 && d.error.norm() <= .25, "NDT point count or distance gate failed.");
    d.s0 = in.ndt_cov + in.ndt_noise_average + state.rot * body_cov[2] * state.rot.transpose();
    d.s = 10. * regularizeNdt(d.s0) + .01 * Mat3::Identity();
    const Eigen::LLT<Mat3> llt(d.s);
    require(llt.info() == Eigen::Success, "NDT Cholesky decomposition failed.");
    d.lower = llt.matrixL();
    d.raw_h = jacobians[2];
    d.z = -d.lower.triangularView<Eigen::Lower>().solve(d.error);
    d.h = d.lower.triangularView<Eigen::Lower>().solve(d.raw_h);
    d.weight = 1. / (1. + d.z.squaredNorm() / 25.);
    obs.pt_h.bottomRows<3>() = d.h;
    obs.pt_z.tail<3>() = d.z;
    obs.pt_R.tail<3>().setConstant(1. / std::max(d.weight, 1e-6));
    return obs;
}

struct Gain {
    Mat k, innovation_cov;
};

Gain pointGain(const Mat& covariance, const ObsShared& obs) {
    // ESKF::updateByPoints 的 1 < M <= 24 分支；solve 与显式求逆数学等价。
    const Mat pht = covariance.leftCols(6) * obs.pt_h.transpose();
    Mat innovation = obs.pt_h * pht.topRows(6);
    innovation.diagonal() += obs.pt_R;
    const Eigen::LDLT<Mat> ldlt(innovation);
    require(ldlt.info() == Eigen::Success && ldlt.isPositive(), "Innovation covariance is not positive definite.");
    return {ldlt.solve(pht.transpose()).transpose(), innovation};
}

Mat informationGain(const Mat& covariance, const ObsShared& obs) {
    const Mat ht_vinv = obs.pt_h.transpose() * obs.pt_R.cwiseInverse().asDiagonal();
    const Mat identity = Mat::Identity(kStateDim, kStateDim);
    const Eigen::LDLT<Mat> prior(covariance);
    require(prior.info() == Eigen::Success && prior.isPositive(), "Prior covariance is not positive definite.");
    Mat information = prior.solve(identity);
    information.topLeftCorner(6, 6) += ht_vinv * obs.pt_h;
    Mat rhs = Mat::Zero(kStateDim, obs.pt_z.size());
    rhs.topRows(6) = ht_vinv;
    const Eigen::LDLT<Mat> ldlt(information);
    require(ldlt.info() == Eigen::Success && ldlt.isPositive(), "Posterior information is not positive definite.");
    return ldlt.solve(rhs);
}

struct Checks {
    double jacobian_error, null_residual;
    int rank;
    Vec singular_values, null_direction;
};

Checks checkLinearization(const Inputs& in, const ObsShared& obs) {
    Mat whitening = Mat::Zero(5, 5);
    for (int i = 0; i < 2; ++i) whitening(i, i) = 1. / obs.planes[i].stddev;
    whitening.bottomRightCorner<3, 3>() =
        obs.ndt.lower.triangularView<Eigen::Lower>().solve(Mat3::Identity());
    // 固定对应关系和白化尺度，用有限差分独立检查解析 H。
    const auto residual = [&](const Vec24& delta) -> Vec {
        const Cloud world = transform(in.predicted.plus(delta), in.body);
        Vec raw(5);
        for (int i = 0; i < 2; ++i) raw(i) = in.normals[i].dot(world[i] - in.centers[i]);
        raw.tail<3>() = world[2] - in.ndt_mean;
        return whitening * raw;
    };
    Mat numeric(5, 6);
    constexpr double epsilon = 1e-6;
    for (int j = 0; j < 6; ++j) {
        Vec24 delta = Vec24::Zero();
        delta(j) = epsilon;
        numeric.col(j) = (residual(delta) - residual(-delta)) / (2. * epsilon);
    }
    Checks checks;
    checks.jacobian_error = (numeric - obs.pt_h).cwiseAbs().maxCoeff();
    require(checks.jacobian_error < 1e-7, "Finite-difference Jacobian check failed.");
    require((residual(Vec24::Zero()) + obs.pt_z).norm() < 1e-10, "Residual sign check failed.");
    const Mat k_cov = pointGain(in.covariance, obs).k;
    require((k_cov - informationGain(in.covariance, obs)).cwiseAbs().maxCoeff() < 1e-9,
            "Covariance and information gain forms disagree.");
    const Eigen::JacobiSVD<Mat> svd(obs.pt_h, Eigen::ComputeFullV);
    checks.singular_values = svd.singularValues();
    checks.rank = static_cast<int>(svd.rank());
    checks.null_direction = svd.matrixV().col(5);
    checks.null_residual = (obs.pt_h * checks.null_direction).norm();
    require(checks.rank == 5 && checks.null_residual < 1e-10, "Observation rank check failed.");
    return checks;
}

struct Iteration {
    ObsShared obs;
    Mat gain;
    Vec24 prior_difference, delta;
    State state;
    bool converged;
};

struct Result {
    Inputs inputs;
    Checks checks;
    ObsShared stage1_obs;
    Gain stage1_gain;
    Vec24 stage1_delta;
    State stage1_state, final_state;
    Mat stage1_covariance;
    Cloud backprop_body, final_world;
    std::vector<Iteration> stage2;
    Vec final_errors;
    Vec3 imu_displacement, rotation_vector, lidar_previous_pos, lidar_pos, lidar_displacement;
    double imu_distance, rotation_angle_degrees, lidar_distance;
};

Result run() {
    Result r;
    r.inputs = makeInputs();
    const Inputs& in = r.inputs;
    State state = in.predicted;
    Mat covariance = in.covariance;
    Cloud body = in.body;
    PointCovs body_cov = in.body_cov;

    // 阶段 1：构造观测 -> 增益 -> 24 维修正 -> 写回状态与协方差。
    r.stage1_obs = assemble(state, covariance, body, body_cov, in, .01);
    r.checks = checkLinearization(in, r.stage1_obs);
    r.stage1_gain = pointGain(covariance, r.stage1_obs);
    r.stage1_delta = r.stage1_gain.k * r.stage1_obs.pt_z;
    covariance = (covariance - r.stage1_gain.k * r.stage1_obs.pt_h * covariance.topRows(6)).eval();
    state = state.plus(r.stage1_delta);
    r.stage1_state = state;
    r.stage1_covariance = covariance;

    // backpropagate：世界点统一到第一阶段末尾的参考机体系。
    const Cloud world = transform(state, body);
    for (int i = 0; i < 3; ++i) {
        body[i] = state.rot.transpose() * (world[i] - state.pos);
        body_cov[i] = pointCovariance(body[i]);  // 保留原项目重新估计点噪声的近似。
    }
    r.backprop_body = body;
    const State prior = state;

    // 阶段 2：每轮重算 H、z、V；中间保持固定先验协方差。
    for (int iteration = 0; iteration < 3; ++iteration) {
        Iteration item;
        item.obs = assemble(state, covariance, body, body_cov, in, .001);
        item.gain = informationGain(covariance, item.obs);
        item.prior_difference = prior.minus(state);
        item.delta = item.gain * item.obs.pt_z;
        if (iteration != 0) {
            item.delta += item.prior_difference
                          - item.gain * item.obs.pt_h * item.prior_difference.head<6>();
        }
        state = state.plus(item.delta);
        item.state = state;
        item.converged = item.delta.head<3>().norm() * 57.3 < .1
                         && item.delta.segment<3>(3).norm() * 100. < .1;
        if (item.converged || iteration == 2) {
            covariance = (covariance - item.gain * item.obs.pt_h * covariance.topRows(6)).eval();
        }
        r.stage2.push_back(item);
        if (item.converged) break;
    }

    r.final_state = state;
    r.final_world = transform(state, body);
    r.final_errors.resize(5);
    for (int i = 0; i < 2; ++i) {
        r.final_errors(i) = in.normals[i].dot(r.final_world[i] - in.centers[i]);
    }
    r.final_errors.tail<3>() = r.final_world[2] - in.ndt_mean;
    r.imu_displacement = state.pos - in.previous.pos;
    r.imu_distance = r.imu_displacement.norm();
    r.rotation_vector = logSO3(in.previous.rot.transpose() * state.rot);
    r.rotation_angle_degrees = r.rotation_vector.norm() * 180. / kPi;
    r.lidar_previous_pos = in.previous.pos + in.previous.rot * in.ext_pos;
    r.lidar_pos = state.pos + state.rot * in.ext_pos;
    r.lidar_displacement = r.lidar_pos - r.lidar_previous_pos;
    r.lidar_distance = r.lidar_displacement.norm();
    const Mat symmetric = .5 * (covariance + covariance.transpose());
    const Eigen::LDLT<Mat> posterior(symmetric);
    require(posterior.info() == Eigen::Success && posterior.isPositive(), "Final covariance is not positive definite.");
    require(std::abs(state.rot.determinant() - 1.) < 1e-10, "Final rotation determinant check failed.");
    return r;
}

// 以下只负责结果输出，不参与滤波计算。
template <class Derived>
void printMatrix(const std::string& label, const Eigen::MatrixBase<Derived>& matrix) {
    std::cout << label << "\n" << matrix << "\n\n";
}

void printState(const std::string& label, const State& state) {
    std::cout << label << "\n";
    printMatrix("R", state.rot);
    printMatrix("位置 p [m]", state.pos.transpose());
    printMatrix("滚转/俯仰/偏航 [degree]", rotationRPY(state.rot).transpose());
}

void printResult(const Result& r) {
    std::cout << std::fixed << std::setprecision(9);
    std::cout << "=== 1. 上一帧与惯性预测 ===\n";
    printState("上一帧", r.inputs.previous);
    printState("预测到当前时间桶", r.inputs.predicted);
    printMatrix("预测协方差左上 6x6", r.inputs.covariance.topLeftCorner(6, 6));
    std::cout << "=== 2. 点坐标和两个倾斜平面 ===\n";
    printMatrix("外参旋转 R_ext", r.inputs.ext_rot);
    printMatrix("外参平移 t_ext", r.inputs.ext_pos.transpose());
    printMatrix("原始点（A/B/C 逐行）", cloudRows(r.inputs.lidar));
    printMatrix("机体系点（A/B/C 逐行）", cloudRows(r.inputs.body));
    printMatrix("预测世界点（A/B/C 逐行）", cloudRows(r.inputs.world));
    for (int i = 0; i < 2; ++i) {
        const auto& d = r.stage1_obs.planes[i];
        std::cout << "平面 " << (i == 0 ? 'A' : 'B') << "\n";
        printMatrix("单位法向 n", r.inputs.normals[i].transpose());
        printMatrix("平面中心 q", r.inputs.centers[i].transpose());
        printMatrix("世界点减中心", d.diff.transpose());
        std::cout << "有符号距离=" << d.error << ", 平面方差=" << d.plane_var
                  << ", 点方差=" << d.point_var << ", 白化标准差=" << d.stddev << "\n";
        printMatrix("未白化的六列雅可比", d.raw_h);
    }
    std::cout << "=== 3. NDT 与五行观测 ===\n";
    printMatrix("NDT 几何误差", r.stage1_obs.ndt.error.transpose());
    printMatrix("NDT 总协方差 S", r.stage1_obs.ndt.s);
    printMatrix("Cholesky 下三角 L", r.stage1_obs.ndt.lower);
    printMatrix("pt_h，列为转x/转y/转z/移x/移y/移z", r.stage1_obs.pt_h);
    printMatrix("pt_z", r.stage1_obs.pt_z.transpose());
    printMatrix("pt_R（观测方差对角线）", r.stage1_obs.pt_R.transpose());
    std::cout << "=== 4. 第一阶段滤波更新 ===\n";
    printMatrix("H P H^T + V", r.stage1_gain.innovation_cov);
    printMatrix("完整 24x5 卡尔曼增益 K", r.stage1_gain.k);
    printMatrix("完整 24 维状态修正 delta_x", r.stage1_delta.transpose());
    printState("第一阶段更新后", r.stage1_state);
    std::cout << "=== 5. 第二阶段整帧迭代 ===\n";
    printMatrix("反投影后的参考机体系点", cloudRows(r.backprop_body));
    for (std::size_t i = 0; i < r.stage2.size(); ++i) {
        const Iteration& item = r.stage2[i];
        std::cout << "迭代 " << i + 1 << ", 收敛=" << std::boolalpha << item.converged << "\n";
        printMatrix("本轮 pt_h", item.obs.pt_h);
        printMatrix("本轮 pt_z", item.obs.pt_z.transpose());
        printMatrix("本轮 pt_R", item.obs.pt_R.transpose());
        printMatrix("完整先验差", item.prior_difference.transpose());
        printMatrix("完整状态修正", item.delta.transpose());
        printState("本轮更新后", item.state);
    }
    std::cout << "=== 6. 最终点云和帧间位移 ===\n";
    printMatrix("最终世界点（A/B/C 逐行）", cloudRows(r.final_world));
    printMatrix("最终米制误差（A/B/Cxyz）", r.final_errors.transpose());
    printMatrix("IMU 原点帧间位移 [m]", r.imu_displacement.transpose());
    std::cout << "IMU 位移长度 [m] = " << r.imu_distance << "\n";
    printMatrix("雷达原点帧间位移 [m]", r.lidar_displacement.transpose());
    std::cout << "雷达位移长度 [m] = " << r.lidar_distance << "\n";
    printMatrix("帧间旋转向量 [rad]", r.rotation_vector.transpose());
    std::cout << "帧间转角 [degree] = " << r.rotation_angle_degrees << "\n";
    std::cout << std::scientific << "有限差分雅可比最大误差 = " << r.checks.jacobian_error
              << ", rank(H) = " << r.checks.rank << ", norm(H*u) = " << r.checks.null_residual << "\n";
    std::cout << "数值核验通过。\n";
}

// 小型只写 JSON 输出器，避免给教学例子增加 JSON 库依赖。
using Fields = std::vector<std::pair<std::string, std::string>>;

std::string jsonNumber(double value) {
    require(std::isfinite(value), "Cannot export a non-finite JSON number.");
    std::ostringstream out;
    out << std::setprecision(17) << value;
    return out.str();
}

std::string jsonArray(const std::vector<std::string>& entries) {
    std::string text = "[";
    for (std::size_t i = 0; i < entries.size(); ++i) text += (i ? "," : "") + entries[i];
    return text + "]";
}

std::string jsonObject(const Fields& entries) {
    std::ostringstream out;
    out << '{';
    for (std::size_t i = 0; i < entries.size(); ++i) {
        if (i) out << ',';
        out << std::quoted(entries[i].first) << ':' << entries[i].second;
    }
    return out.str() + '}';
}

template <class Derived>
std::string jsonVector(const Eigen::MatrixBase<Derived>& vector) {
    std::vector<std::string> entries;
    for (Eigen::Index i = 0; i < vector.size(); ++i) entries.push_back(jsonNumber(vector.derived().coeff(i)));
    return jsonArray(entries);
}

template <class Derived>
std::string jsonMatrix(const Eigen::MatrixBase<Derived>& matrix) {
    std::vector<std::string> rows;
    for (Eigen::Index i = 0; i < matrix.rows(); ++i) rows.push_back(jsonVector(matrix.row(i)));
    return jsonArray(rows);
}

std::string jsonState(const State& s) {
    Vec24 values = Vec24::Zero();
    values.segment<21>(3) << s.pos, s.vel, s.ba, s.bw, s.grav, s.imu_a, s.imu_w;
    return jsonObject({{"rot", jsonMatrix(s.rot)}, {"pos", jsonVector(s.pos)},
                       {"rpy_degrees", jsonVector(rotationRPY(s.rot))}, {"values", jsonVector(values)}});
}

std::string jsonDetails(const ObsShared& obs) {
    std::vector<std::string> planes;
    for (const PlaneDetail& d : obs.planes) {
        planes.push_back(jsonObject({{"diff", jsonVector(d.diff)}, {"error", jsonNumber(d.error)},
            {"plane_var", jsonNumber(d.plane_var)}, {"point_var", jsonNumber(d.point_var)},
            {"gate_var", jsonNumber(d.gate_var)}, {"variance", jsonNumber(d.variance)},
            {"std", jsonNumber(d.stddev)}, {"weight", jsonNumber(d.weight)}, {"z", jsonNumber(d.z)},
            {"raw_h", jsonVector(d.raw_h)}, {"h", jsonVector(d.h)}}));
    }
    const NdtDetail& d = obs.ndt;
    const std::string ndt = jsonObject({{"error", jsonVector(d.error)}, {"s0", jsonMatrix(d.s0)},
        {"s", jsonMatrix(d.s)}, {"lower", jsonMatrix(d.lower)}, {"raw_h", jsonMatrix(d.raw_h)},
        {"h", jsonMatrix(d.h)}, {"z", jsonVector(d.z)}, {"weight", jsonNumber(d.weight)}});
    return jsonObject({{"world", jsonMatrix(cloudRows(obs.world))}, {"planes", jsonArray(planes)}, {"ndt", ndt}});
}

void writeJson(const Result& r, const std::string& path) {
    const Inputs& in = r.inputs;
    Mat normals(2, 3), centers(2, 3);
    for (int i = 0; i < 2; ++i) {
        normals.row(i) = in.normals[i].transpose();
        centers.row(i) = in.centers[i].transpose();
    }
    std::vector<std::string> body_cov, cov_nq, iterations;
    for (const Mat3& cov : in.body_cov) body_cov.push_back(jsonMatrix(cov));
    for (const auto& cov : in.cov_nq) cov_nq.push_back(jsonMatrix(cov));
    for (const Iteration& item : r.stage2) {
        iterations.push_back(jsonObject({{"h", jsonMatrix(item.obs.pt_h)}, {"z", jsonVector(item.obs.pt_z)},
            {"variances", jsonVector(item.obs.pt_R)}, {"gain", jsonMatrix(item.gain)},
            {"prior_difference", jsonVector(item.prior_difference)}, {"delta", jsonVector(item.delta)},
            {"state", jsonState(item.state)}, {"converged", item.converged ? "true" : "false"}}));
    }
    const std::string inputs = jsonObject({{"previous", jsonState(in.previous)}, {"p0", jsonMatrix(in.p0)},
        {"predicted", jsonState(in.predicted)}, {"covariance", jsonMatrix(in.covariance)},
        {"f", jsonMatrix(in.f)}, {"q", jsonMatrix(in.q)}, {"ext_rot", jsonMatrix(in.ext_rot)},
        {"ext_pos", jsonVector(in.ext_pos)}, {"lidar", jsonMatrix(cloudRows(in.lidar))},
        {"body", jsonMatrix(cloudRows(in.body))}, {"body_cov", jsonArray(body_cov)},
        {"world", jsonMatrix(cloudRows(in.world))}, {"normals", jsonMatrix(normals)},
        {"centers", jsonMatrix(centers)}, {"cov_nq", jsonArray(cov_nq)},
        {"ndt", jsonObject({{"mean", jsonVector(in.ndt_mean)}, {"cov", jsonMatrix(in.ndt_cov)},
            {"noise_average", jsonMatrix(in.ndt_noise_average)}, {"count", std::to_string(in.ndt_count)}})}});
    const std::string checks = jsonObject({{"jacobian_max_error", jsonNumber(r.checks.jacobian_error)},
        {"rank", std::to_string(r.checks.rank)}, {"singular_values", jsonVector(r.checks.singular_values)},
        {"unobserved_direction", jsonVector(r.checks.null_direction)},
        {"null_residual_norm", jsonNumber(r.checks.null_residual)}});
    const std::string first = jsonObject({{"h", jsonMatrix(r.stage1_obs.pt_h)}, {"z", jsonVector(r.stage1_obs.pt_z)},
        {"variances", jsonVector(r.stage1_obs.pt_R)}, {"details", jsonDetails(r.stage1_obs)},
        {"innovation_cov", jsonMatrix(r.stage1_gain.innovation_cov)}, {"gain", jsonMatrix(r.stage1_gain.k)},
        {"delta", jsonVector(r.stage1_delta)}, {"state", jsonState(r.stage1_state)},
        {"covariance", jsonMatrix(r.stage1_covariance)}});
    const std::string final = jsonObject({{"state", jsonState(r.final_state)},
        {"world", jsonMatrix(cloudRows(r.final_world))}, {"errors", jsonVector(r.final_errors)},
        {"imu_displacement", jsonVector(r.imu_displacement)}, {"imu_distance", jsonNumber(r.imu_distance)},
        {"rotation_vector", jsonVector(r.rotation_vector)}, {"rotation_angle_degrees", jsonNumber(r.rotation_angle_degrees)},
        {"lidar_previous_pos", jsonVector(r.lidar_previous_pos)}, {"lidar_pos", jsonVector(r.lidar_pos)},
        {"lidar_displacement", jsonVector(r.lidar_displacement)}, {"lidar_distance", jsonNumber(r.lidar_distance)}});
    std::ofstream output(path);
    require(output.is_open(), "Cannot open JSON output: " + path);
    output << jsonObject({{"inputs", inputs}, {"checks", checks}, {"stage1", first},
        {"backprop_body", jsonMatrix(cloudRows(r.backprop_body))}, {"stage2", jsonArray(iterations)}, {"final", final}}) << '\n';
    require(output.good(), "Cannot write JSON output: " + path);
}

}  // namespace example

int main(int argc, char** argv) {
    if (argc == 2 && (std::string(argv[1]) == "--help" || std::string(argv[1]) == "-h")) {
        std::cout << "Usage: " << argv[0] << " [--json OUTPUT.json]\n";
        return 0;
    }
    if (argc != 1 && !(argc == 3 && std::string(argv[1]) == "--json")) {
        std::cerr << "Usage: " << argv[0] << " [--json OUTPUT.json]\n";
        return 2;
    }
    try {
        const example::Result result = example::run();
        example::printResult(result);
        if (argc == 3) {
            example::writeJson(result, argv[2]);
            std::cout << "全部中间结果已导出到 " << argv[2] << '\n';
        }
    } catch (const std::exception& error) {
        std::cerr << "计算失败：" << error.what() << '\n';
        return 1;
    }
    return 0;
}
