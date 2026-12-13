// Copyright (c) 2025-present WATonomous. All rights reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

#include <gtsam/inference/Symbol.h>
#include <gtsam/navigation/ImuBias.h>
#include <gtsam/navigation/ImuFactor.h>
#include <gtsam/navigation/NavState.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>

#include <algorithm>
#include <cmath>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <vector>

namespace eidos
{

/// Priors and random walk of the velocity / bias states the IMU factor chain adds to the graph.
struct ImuChainParams
{
  double velocity_sigma = 3.0;  ///< m/s, prior on the velocity where a chain starts
  double acc_bias_sigma = 0.1;  ///< m/s^2, prior on the accelerometer bias where a chain starts
  double gyr_bias_sigma = 1e-3;  ///< rad/s, prior on the gyro bias where a chain starts
  double acc_bias_rw = 1e-3;  ///< m/s^2/sqrt(s), accelerometer bias random walk between states
  /// rad/s/sqrt(s), gyro bias random walk between states. Looser (1e-4), the creator's loosely declared yaw lets the
  /// estimate swing by 1e-3 rad/s within seconds, 0.5 deg of heading per 10 s.
  double gyr_bias_rw = 3e-5;
};

/// Whether a window of (body-frame) gyro readings was still: RMS of the gyro norm below `threshold`.
template <typename Container>
bool gyroStill(const Container & gyro, double threshold)
{
  if (gyro.empty()) return false;
  double sq = 0.0;
  for (const auto & g : gyro) sq += g.squaredNorm();
  return std::sqrt(sq / static_cast<double>(gyro.size())) < threshold;
}

/**
 * @brief Moves accelerometer readings from the IMU's position to the body origin (lever-arm compensation).
 *
 * gtsam::ImuFactor relates the poses and velocities of the body origin (base_link), so it must integrate the specific
 * force there. An IMU at r (its position in the body frame) also feels the tangential and centripetal acceleration of
 * the arm, f_imu = f_origin + alpha x r + w x (w x r). The angular acceleration alpha is the backward difference of
 * consecutive gyro readings: integrated over a window it sums to the change of w, so gyro noise does not accumulate.
 */
class LeverArm
{
public:
  /// @param r IMU position in the body frame (m). @param max_dt Longer steps (the plugin does not integrate them)
  /// get no tangential term.
  explicit LeverArm(const Eigen::Vector3d & r = Eigen::Vector3d::Zero(), double max_dt = 0.1)
  : r_(r)
  , max_dt_(max_dt)
  {}

  void setArm(const Eigen::Vector3d & r)
  {
    r_ = r;
  }

  /**
   * @brief Specific force at the body origin from one IMU sample.
   * @param t Sample stamp (s); samples are expected in time order (others get no tangential term).
   * @param acc Accelerometer reading, already rotated into the body frame.
   * @param gyr Gyro reading in the body frame.
   */
  Eigen::Vector3d compensate(double t, const Eigen::Vector3d & acc, const Eigen::Vector3d & gyr)
  {
    Eigen::Vector3d alpha = Eigen::Vector3d::Zero();
    const double dt = t - t_prev_;
    if (has_prev_ && dt > 0.0 && dt < max_dt_) alpha = (gyr - gyr_prev_) / dt;
    has_prev_ = true;
    t_prev_ = t;
    gyr_prev_ = gyr;
    if (r_.isZero()) return acc;
    return acc - alpha.cross(r_) - gyr.cross(gyr.cross(r_));
  }

private:
  Eigen::Vector3d r_;
  double max_dt_;
  bool has_prev_ = false;
  double t_prev_ = 0.0;
  Eigen::Vector3d gyr_prev_ = Eigen::Vector3d::Zero();
};

/// Prior and estimator settings of the IMU's yaw in the body frame (see ImuYawCalibration).
struct ImuYawParams
{
  double sigma = 0.05;  ///< rad, standard deviation of the yaw the readings were rotated with (0: exact)
  bool estimate = true;  ///< refine the yaw online from the state creator's relative poses
  int block_windows = 8;  ///< IMU windows (consecutive state pairs) per estimation block
  double block_seconds = 10.0;  ///< a block also ends once it spans this long
  double pose_sigma = 0.05;  ///< m, initial guess of the creator's relative-position noise (re-estimated from the data)
};

/**
 * @brief Online estimate of how far the IMU's axes are yawed from where the extrinsic rotation puts them, and the
 *        covariance that uncertainty adds to a preintegrated window.
 *
 * If the IMU's axes are in truth yawed by psi (a_true = Rz(psi) a_used), every horizontal acceleration is
 * cross-coupled by sin(psi): braking at 2 m/s^2 with psi = 3 deg reads as 0.1 m/s^2 sideways, several times the
 * preintegrated sigma and the same in every window, so the stiff IMU chain bends the trajectory. Roll/pitch errors
 * matter far less: with an IMU that measures gravity they act as a constant accelerometer bias, which the bias states
 * absorb.
 *
 * Estimate: over a block of consecutive windows the mean velocity of each window is known twice, from the state
 * creator's relative translation (u_k = t_k / dt_k, noisy but unbiased) and from the IMU up to the block's unknown
 * start velocity w (m_k = the IMU's velocity change since the block start + its mean within the window). In the
 * block's start frame, u_k - m_k = w + psi * (z x m_k^sf) + noise, with m^sf the part of m_k the accelerometer
 * measured (gravity excluded): a line fit per block with a common slope psi. The sums are kept over all blocks
 * together with a Gaussian prior (0, sigma), and the creator's noise is estimated from the residuals. A block whose
 * residuals are far above that noise (a jump of the creator) is left out. One turn or one hard stop gives psi to a
 * few tenths of a degree.
 *
 * Use (SLAM thread): rotate the samples of a window with Rz(applied()) before integrating it, add
 * withYawUncertainty(pim, windowSigma()) to the graph, then add() the window, or breakBlock() where the chain has a
 * gap. applied() changes only when a block closes, so every window of a block is rotated alike.
 */
class ImuYawCalibration
{
public:
  void configure(const ImuYawParams & params)
  {
    params_ = params;
    reset();
  }

  /// Forget everything (a new sensor configuration). The estimate describes the mount: sessions keep it.
  void reset()
  {
    breakBlock();
    sxx_ = 0.0;
    sxpsi_ = 0.0;
    rss_ = 0.0;
    dof_ = 0;
    blocks_ = 0;
    rejected_ = 0;
    applied_ = 0.0;
  }

  /// Yaw (rad, about the body z axis) to rotate the samples of the current block's windows with.
  double applied() const
  {
    return applied_;
  }

  /// Standard deviation (rad) of the yaw the current windows are rotated with: the prior until data arrive.
  double sigma() const
  {
    if (!(params_.sigma > 0.0)) return 0.0;
    if (!params_.estimate) return params_.sigma;
    const double posterior = 1.0 / std::sqrt(1.0 / (params_.sigma * params_.sigma) + sxx_ / noiseVariance());
    return std::max(std::min(params_.sigma, kSigmaFloor), posterior);
  }

  /**
   * @brief Yaw standard deviation (rad) to give one window's covariance (withYawUncertainty). The yaw error is common
   *        to all windows, while the graph averages the windows' errors down as independent ones: a window gets
   *        block_windows times the variance to make up for that.
   */
  double windowSigma() const
  {
    return sigma() * std::sqrt(static_cast<double>(std::max(1, params_.block_windows)));
  }

  /// The creator's relative-position noise per axis (m), estimated from the block residuals.
  double poseNoise() const
  {
    return std::sqrt(noiseVariance());
  }

  int blocks() const
  {
    return blocks_;
  }

  int rejectedBlocks() const
  {
    return rejected_;
  }

  /// A gap in the chain (unusable window, new session): the open block ends here.
  /// @return true if the estimate changed.
  bool breakBlock()
  {
    const bool changed = closeBlock();
    block_.clear();
    block_time_ = 0.0;
    to_start_ = gtsam::Rot3();
    dv_measured_.setZero();
    dv_gravity_.setZero();
    return changed;
  }

  /**
   * @brief Add the window between two consecutive states.
   * @param relative Pose of the new state in the previous state's frame, as its creator measured it.
   * @param pim The window, integrated from samples rotated with applied().
   * @param previous_rotation Attitude of the previous state (for the gravity the window contains).
   * @param n_gravity Gravity in the world frame, as in the preintegration parameters.
   * @return true if a block closed and the estimate changed.
   */
  bool add(
    const gtsam::Pose3 & relative,
    const gtsam::PreintegratedImuMeasurements & pim,
    const gtsam::Rot3 & previous_rotation,
    const gtsam::Vector3 & n_gravity)
  {
    if (!params_.estimate || !(params_.sigma > 0.0)) return false;
    const double dt = pim.deltaTij();
    // A long window says little about the yaw, and the IMU's drift over it is not in the weights
    if (!(dt > 1e-3) || dt > kMaxWindowSeconds) return breakBlock();
    const gtsam::Vector3 g_body = previous_rotation.unrotate(n_gravity);
    // Mean velocity over the window, in the previous state's frame: by the creator, and by the IMU less the block's
    // start velocity (measured part and gravity part).
    const gtsam::Vector3 u = relative.translation() / dt;
    const gtsam::Vector3 m_measured = dv_measured_ + pim.deltaPij() / dt;
    const gtsam::Vector3 m_gravity = dv_gravity_ + 0.5 * dt * g_body;
    const gtsam::Vector3 x = to_start_.rotate(gtsam::Vector3::UnitZ().cross(m_measured));
    const gtsam::Vector3 y = to_start_.rotate(u - m_measured - m_gravity);
    // Weight: a relative position with noise s per axis gives a mean velocity with s / dt.
    block_.push_back({x.head<2>(), y.head<2>(), dt * dt});
    block_time_ += dt;
    // Velocity change since the block start, in the new state's frame
    const gtsam::Rot3 delta = pim.deltaRij();
    dv_measured_ = delta.unrotate(dv_measured_ + pim.deltaVij());
    dv_gravity_ = delta.unrotate(dv_gravity_ + dt * g_body);
    to_start_ = to_start_ * delta;
    if (static_cast<int>(block_.size()) >= params_.block_windows || block_time_ >= params_.block_seconds) {
      return breakBlock();
    }
    return false;
  }

  /**
   * @brief The window with the yaw uncertainty in its covariance: a yaw error d moves the preintegrated rotation
   * vector, position and velocity by d * (z x each), the same way in all three (rank one).
   */
  static gtsam::PreintegratedImuMeasurements withYawUncertainty(
    const gtsam::PreintegratedImuMeasurements & pim, double sigma)
  {
    if (!(sigma > 0.0)) return pim;
    const gtsam::Vector3 z = gtsam::Vector3::UnitZ();
    gtsam::Vector9 direction;
    direction << z.cross(gtsam::Rot3::Logmap(pim.deltaRij())), z.cross(pim.deltaPij()), z.cross(pim.deltaVij());
    const gtsam::Matrix9 covariance = pim.preintMeasCov() + sigma * sigma * direction * direction.transpose();
    return gtsam::PreintegratedImuMeasurements(pim, covariance);
  }

private:
  struct Row
  {
    Eigen::Vector2d x;
    Eigen::Vector2d y;
    double weight;
  };

  static constexpr double kMaxWindowSeconds = 2.0;  ///< longer windows are not used for the estimate
  static constexpr double kSigmaFloor = 0.005;  ///< rad: the estimate wanders by about this over a long drive
  static constexpr double kNoiseDofPrior = 16.0;  ///< weight of params_.pose_sigma in the noise estimate
  static constexpr double kOutlierVarianceRatio = 25.0;  ///< a block this far above the noise is left out
  static constexpr double kMaxSigmas = 3.0;  ///< the estimate stays within this many prior sigmas

  double noiseVariance() const
  {
    return (rss_ + kNoiseDofPrior * params_.pose_sigma * params_.pose_sigma) /
           (static_cast<double>(dof_) + kNoiseDofPrior);
  }

  double estimate() const
  {
    const double v = noiseVariance();
    const double yaw = (sxpsi_ / v) / (1.0 / (params_.sigma * params_.sigma) + sxx_ / v);
    return std::clamp(yaw, -kMaxSigmas * params_.sigma, kMaxSigmas * params_.sigma);
  }

  /// Fold the open block into the sums. @return true if applied() changed.
  bool closeBlock()
  {
    if (block_.size() < 3) return false;
    double w_sum = 0.0;
    Eigen::Vector2d x_mean = Eigen::Vector2d::Zero(), y_mean = Eigen::Vector2d::Zero();
    for (const Row & r : block_) {
      w_sum += r.weight;
      x_mean += r.weight * r.x;
      y_mean += r.weight * r.y;
    }
    x_mean /= w_sum;
    y_mean /= w_sum;
    double sxx = 0.0, sxy = 0.0, syy = 0.0;
    for (const Row & r : block_) {
      const Eigen::Vector2d x = r.x - x_mean, y = r.y - y_mean;
      sxx += r.weight * x.squaredNorm();
      sxy += r.weight * x.dot(y);
      syy += r.weight * y.squaredNorm();
    }
    // Residuals of the block under its own best slope: two axes, n - 1 free rows, one slope.
    const double own_rss = std::max(0.0, sxx > 0.0 ? syy - sxy * sxy / sxx : syy);
    const double own_dof = 2.0 * (static_cast<double>(block_.size()) - 1.0) - 1.0;
    if (own_rss / own_dof > kOutlierVarianceRatio * noiseVariance()) {
      ++rejected_;
      return false;
    }
    sxx_ += sxx;
    sxpsi_ += sxx * applied_ + sxy;  // the block measured the yaw missing on top of applied_
    ++blocks_;
    const double missing = estimate() - applied_;
    rss_ += std::max(0.0, syy - 2.0 * missing * sxy + missing * missing * sxx) / 2.0;  // per axis
    dof_ += static_cast<int>(block_.size()) - 1;
    const double before = applied_;
    applied_ = estimate();
    return applied_ != before;
  }

  ImuYawParams params_;
  std::vector<Row> block_;
  double block_time_ = 0.0;
  gtsam::Rot3 to_start_;  ///< previous state's frame -> block start frame
  gtsam::Vector3 dv_measured_ = gtsam::Vector3::Zero();  ///< accelerometer part of the velocity change since the start
  gtsam::Vector3 dv_gravity_ = gtsam::Vector3::Zero();  ///< gravity part of it (both in the previous state's frame)
  double sxx_ = 0.0;  ///< sum over blocks of weight * |x|^2 (centred)
  double sxpsi_ = 0.0;  ///< sum over blocks of sxx * (applied + missing)
  double rss_ = 0.0;  ///< weighted residual sum per axis (m^2)
  int dof_ = 0;
  int blocks_ = 0;
  int rejected_ = 0;
  double applied_ = 0.0;
};

/// How the IMU factor treats the state creator's relative rotation (see CreatorRotationAnchor).
struct CreatorRotationParams
{
  /// rad per axis: standard deviation of the anchor on the creator's relative rotation (0: no anchor, the gyro
  /// defines the relative rotation). The order of the creator's keyframe-to-keyframe rotation noise; much tighter is
  /// too stiff against GPS and loop-closure corrections.
  double sigma = 0.003;
  /// rad: a window in which the creator's relative rotation and the gyro's differ by more than this gets no anchor:
  /// the creator's match is taken as failed and the gyro decides.
  double gate = 0.05;
};

/// Rotation-only between factor on two Pose3 states: Logmap(measured^-1 * R_i^-1 * R_j). The positions are free.
class RelativeRotationFactor : public gtsam::NoiseModelFactorN<gtsam::Pose3, gtsam::Pose3>
{
public:
  using Base = gtsam::NoiseModelFactorN<gtsam::Pose3, gtsam::Pose3>;

  RelativeRotationFactor(
    gtsam::Key key_i, gtsam::Key key_j, const gtsam::Rot3 & measured, const gtsam::SharedNoiseModel & model)
  : Base(model, key_i, key_j)
  , measured_(measured)
  {}

  gtsam::Vector evaluateError(
    const gtsam::Pose3 & pose_i,
    const gtsam::Pose3 & pose_j,
    boost::optional<gtsam::Matrix &> H_i = boost::none,
    boost::optional<gtsam::Matrix &> H_j = boost::none) const override
  {
    gtsam::Matrix3 H_between_i, H_between_j, H_log;
    const bool jacobians = H_i || H_j;
    const gtsam::Rot3 relative = pose_i.rotation().between(
      pose_j.rotation(), jacobians ? &H_between_i : nullptr, jacobians ? &H_between_j : nullptr);
    const gtsam::Vector3 error = gtsam::Rot3::Logmap(measured_.between(relative), jacobians ? &H_log : nullptr);
    // A Pose3 tangent is [rotation, translation]: the translation columns are zero
    if (H_i) {
      *H_i = gtsam::Matrix::Zero(3, 6);
      H_i->leftCols<3>() = H_log * H_between_i;
    }
    if (H_j) {
      *H_j = gtsam::Matrix::Zero(3, 6);
      H_j->leftCols<3>() = H_log * H_between_j;
    }
    return error;
  }

  gtsam::NonlinearFactor::shared_ptr clone() const override
  {
    return boost::static_pointer_cast<gtsam::NonlinearFactor>(
      gtsam::NonlinearFactor::shared_ptr(new RelativeRotationFactor(*this)));
  }

  const gtsam::Rot3 & measured() const
  {
    return measured_;
  }

private:
  gtsam::Rot3 measured_;
};

/**
 * @brief Keeps the attitude of the states the state creator's: the creator's relative rotation, vouched for by the
 *        gyro, instead of the gyro's own.
 *
 * A creator that matches scans against a map (LISO) hands the graph a BetweenFactor whose translation is expressed in
 * the previous state's body frame, as the creator estimated that frame. Its positions are good, while its
 * per-keyframe yaw carries a few mrad of noise and is declared far looser than that. A gtsam::ImuFactor between the
 * same states, with a far tighter gyro, then takes over the yaw of every state, and each creator translation is
 * rotated by the difference between the two yaws: an error that goes into the position and never back.
 *
 * Both measure the same rotation. Where they agree (within `gate`), a RelativeRotationFactor with the creator's value
 * and `sigma` ties the states, so that the creator's translations stay where it measured them. The window's own
 * rotation rows are loosened to kImuLoosening x sigma, so that they still observe the gyro bias without competing
 * with the anchor. Where they disagree by more than `gate`, the creator's match failed: no anchor, and the gyro
 * decides.
 */
class CreatorRotationAnchor
{
public:
  static constexpr double kImuLoosening = 5.0;  ///< sigma of the window's rotation rows, in anchor sigmas

  struct Result
  {
    gtsam::PreintegratedImuMeasurements pim;  ///< the window, rotation rows loosened where anchored
    gtsam::NonlinearFactor::shared_ptr factor;  ///< the anchor, null where there is none
    double disagreement = 0.0;  ///< rad, angle between the creator's relative rotation and the gyro's
    bool gated = false;  ///< the disagreement exceeded the gate (no anchor)
  };

  /**
   * @param key_i, key_j Pose keys of the previous and the new state.
   * @param creator_relative The new state's pose in the previous state's frame, as its creator estimated it.
   * @param pim The preintegrated window between the two states.
   */
  static Result make(
    gtsam::Key key_i,
    gtsam::Key key_j,
    const gtsam::Rot3 & creator_relative,
    const gtsam::PreintegratedImuMeasurements & pim,
    const CreatorRotationParams & params)
  {
    Result out{pim, nullptr, 0.0, false};
    if (!(params.sigma > 0.0)) return out;
    out.disagreement = gtsam::Rot3::Logmap(pim.deltaRij().between(creator_relative)).norm();
    if (!std::isfinite(out.disagreement) || out.disagreement > params.gate) {
      out.gated = true;
      return out;
    }
    out.factor = gtsam::make_shared<RelativeRotationFactor>(
      key_i, key_j, creator_relative, gtsam::noiseModel::Isotropic::Sigma(3, params.sigma));
    gtsam::Matrix9 covariance = pim.preintMeasCov();
    const double loosened = kImuLoosening * params.sigma;
    covariance.topLeftCorner<3, 3>() += loosened * loosened * gtsam::Matrix3::Identity();
    out.pim = gtsam::PreintegratedImuMeasurements(pim, covariance);
    return out;
  }
};

/**
 * @brief Velocity and IMU-bias states alongside the pose states, and the gtsam::ImuFactor chain between them (the
 *        ROS-free core of ImuFactor).
 *
 * For a pose state Symbol('x', k) the chain uses V(k) = Symbol('v', k) (world-frame velocity, gtsam::Vector3) and
 * B(k) = Symbol('b', k) (gtsam::imuBias::ConstantBias). Between two consecutive states i, j whose IMU window is
 * usable it adds gtsam::ImuFactor(X(i), V(i), X(j), V(j), B(i)) and a bias random-walk BetweenFactor(B(i), B(j)),
 * with initial values for V(j) and B(j).
 *
 * A chain (re)starts at a state whose V/B are not in the graph: the first state of a session, a state after an
 * unusable IMU window, or a state whose IMU factor the core dropped. There it adds priors on V(i) and B(i) at the
 * best estimates, so every V/B variable is determined as soon as it exists. update() learns from the optimised values
 * whether V/B of the last state are in the graph.
 *
 * Usage per state (SLAM thread): link() when the IMU window from the last state is usable, else skip(); update()
 * after every optimisation; reset() at the start of a tracking session.
 */
class ImuChain
{
public:
  /// Result of link(): the factors and the initial values of new V/B variables.
  struct Link
  {
    std::vector<gtsam::NonlinearFactor::shared_ptr> factors;
    gtsam::Values values;
    bool started = false;  ///< the chain (re)started at the previous state (priors added)
  };

  static gtsam::Key velocityKey(gtsam::Key x)
  {
    return gtsam::Symbol('v', gtsam::Symbol(x).index());
  }

  static gtsam::Key biasKey(gtsam::Key x)
  {
    return gtsam::Symbol('b', gtsam::Symbol(x).index());
  }

  void setParams(const ImuChainParams & params)
  {
    params_ = params;
  }

  /// New tracking session: no state yet, zero velocity, the given bias (e.g. the warm-up estimate).
  void reset(const gtsam::imuBias::ConstantBias & bias)
  {
    has_last_ = false;
    in_graph_ = false;
    velocity_body_.setZero();
    bias_ = bias;
  }

  /**
   * @brief Record a state that gets no IMU factor (first state of a session, or an unusable window before it).
   * @param key Pose key of the state.
   * @param pose Best estimate of its pose (e.g. the creator's initial estimate).
   */
  void skip(gtsam::Key key, const gtsam::Pose3 & pose)
  {
    has_last_ = true;
    last_key_ = key;
    last_pose_ = pose;
    in_graph_ = false;  // V/B of this state do not exist: the chain restarts here
  }

  /**
   * @brief Link the last state to a new one with the preintegrated window between them.
   * @param key Pose key of the new state.
   * @param pim Measurements integrated from the last state's time to the new state's, with biasHat == bias().
   * @return Factors and values to latch; empty if there is no last state (call skip() instead).
   */
  Link link(gtsam::Key key, const gtsam::PreintegratedImuMeasurements & pim)
  {
    Link out;
    if (!has_last_) return out;
    const gtsam::Key xi = last_key_;
    const gtsam::Key vi = velocityKey(xi);
    const gtsam::Key bi = biasKey(xi);
    const gtsam::Vector3 v_i = velocity();

    if (!in_graph_) {
      out.factors.push_back(gtsam::make_shared<gtsam::PriorFactor<gtsam::Vector3>>(
        vi, v_i, gtsam::noiseModel::Isotropic::Sigma(3, params_.velocity_sigma)));
      out.factors.push_back(gtsam::make_shared<gtsam::PriorFactor<gtsam::imuBias::ConstantBias>>(
        bi, bias_, biasSigmas(params_.acc_bias_sigma, params_.gyr_bias_sigma, 1.0)));
      out.values.insert(vi, v_i);
      out.values.insert(bi, bias_);
      out.started = true;
    }

    out.factors.push_back(gtsam::make_shared<gtsam::ImuFactor>(xi, vi, key, velocityKey(key), bi, pim));
    out.factors.push_back(gtsam::make_shared<gtsam::BetweenFactor<gtsam::imuBias::ConstantBias>>(
      bi,
      biasKey(key),
      gtsam::imuBias::ConstantBias(),
      biasSigmas(params_.acc_bias_rw, params_.gyr_bias_rw, std::sqrt(std::max(pim.deltaTij(), 1e-3)))));

    const gtsam::NavState predicted = pim.predict(gtsam::NavState(last_pose_, v_i), bias_);
    out.values.insert(velocityKey(key), gtsam::Vector3(predicted.v()));
    out.values.insert(biasKey(key), bias_);

    last_key_ = key;
    last_pose_ = predicted.pose();
    velocity_body_ = predicted.pose().rotation().unrotate(predicted.v());
    in_graph_ = true;  // pending: confirmed or withdrawn by update()
    return out;
  }

  /**
   * @brief Take the optimised estimates of the last state, and learn whether its V/B made it into the graph.
   * @return true if V and B of the last state are in `values`.
   */
  bool update(const gtsam::Values & values)
  {
    if (!has_last_) return false;
    if (values.exists(last_key_)) last_pose_ = values.at<gtsam::Pose3>(last_key_);
    const gtsam::Key v = velocityKey(last_key_);
    const gtsam::Key b = biasKey(last_key_);
    in_graph_ = values.exists(v) && values.exists(b);
    if (in_graph_) {
      velocity_body_ = last_pose_.rotation().unrotate(values.at<gtsam::Vector3>(v));
      bias_ = values.at<gtsam::imuBias::ConstantBias>(b);
    }
    return in_graph_;
  }

  bool hasLast() const
  {
    return has_last_;
  }

  gtsam::Key lastKey() const
  {
    return last_key_;
  }

  /// Whether V/B of the last state are in the graph (or latched in this tick).
  bool inGraph() const
  {
    return in_graph_;
  }

  /// Best estimate of the last state's pose and world-frame velocity (the body-frame velocity is carried across
  /// states that get no IMU factor).
  gtsam::NavState state() const
  {
    return gtsam::NavState(last_pose_, velocity());
  }

  const gtsam::imuBias::ConstantBias & bias() const
  {
    return bias_;
  }

private:
  gtsam::Vector3 velocity() const
  {
    return last_pose_.rotation().rotate(velocity_body_);
  }

  /// Diagonal sigmas in ConstantBias order [acc3, gyro3], times `scale`.
  static gtsam::SharedNoiseModel biasSigmas(double acc, double gyr, double scale)
  {
    return gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector6() << acc, acc, acc, gyr, gyr, gyr).finished() * scale);
  }

  ImuChainParams params_;
  bool has_last_ = false;
  bool in_graph_ = false;
  gtsam::Key last_key_ = 0;
  gtsam::Pose3 last_pose_;
  gtsam::Vector3 velocity_body_ = gtsam::Vector3::Zero();
  gtsam::imuBias::ConstantBias bias_;
};

}  // namespace eidos
