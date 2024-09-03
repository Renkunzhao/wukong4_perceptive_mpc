//
// Created by rgrandia on 02.03.20.
//

#include "ocs2_anymal_commands/ReferenceExtrapolation.h"

#include <ocs2_anymal_commands/TerrainAdaptation.h>
#include <ocs2_switched_model_interface/core/Rotations.h>
#include <ocs2_switched_model_interface/terrain/PlaneFitting.h>
#include <grid_map_filters_rsl/lookup.hpp>

namespace switched_model {

namespace {
void addVelocitiesFromFiniteDifference(BaseReferenceTrajectory& baseRef) {
  auto N = baseRef.time.size();
  if (N <= 1) {
    return;
  }

  baseRef.linearVelocityInWorld.clear();
  baseRef.angularVelocityInWorld.clear();
  baseRef.linearVelocityInWorld.reserve(N);
  baseRef.angularVelocityInWorld.reserve(N);

  for (int k = 0; (k + 1) < baseRef.time.size(); ++k) {
    auto dt = baseRef.time[k + 1] - baseRef.time[k];
    baseRef.angularVelocityInWorld.push_back(rotationErrorInWorldEulerXYZ(baseRef.eulerXyz[k + 1], baseRef.eulerXyz[k]) / dt);
    baseRef.linearVelocityInWorld.push_back((baseRef.positionInWorld[k + 1] - baseRef.positionInWorld[k]) / dt);
  }

  auto dt = baseRef.time[N - 1] - baseRef.time[N - 2];
  baseRef.angularVelocityInWorld.push_back(rotationErrorInWorldEulerXYZ(baseRef.eulerXyz[N - 1], baseRef.eulerXyz[N - 2]) / dt);
  baseRef.linearVelocityInWorld.push_back((baseRef.positionInWorld[N - 1] - baseRef.positionInWorld[N - 2]) / dt);
}
}  // namespace

Eigen::Vector2d velocityCommand2dInWorld(double headingVelocity, double lateralVelocity, double yaw) {
  Eigen::Vector2d commandInBase{headingVelocity, lateralVelocity};
  rotateInPlace2d(commandInBase, yaw);
  return commandInBase;
}

Base2dReferenceTrajectory generate2DExtrapolatedBaseReference(const BaseReferenceHorizon& horizon, const BaseReferenceState& initialState,
                                                              const BaseReferenceCommand& command) {
  const double dt = horizon.dt;

  Base2dReferenceTrajectory baseRef;
  baseRef.time.reserve(horizon.N);
  baseRef.yaw.reserve(horizon.N);
  baseRef.positionInWorld.reserve(horizon.N);

  baseRef.time.push_back(initialState.t0);

  // Project position and orientation to horizontal plane
  baseRef.positionInWorld.emplace_back(initialState.positionInWorld.x(), initialState.positionInWorld.y());
  baseRef.yaw.emplace_back(alignDesiredOrientationToTerrain(initialState.eulerXyz, TerrainPlane()).z());

  for (int k = 1; k < horizon.N; ++k) {
    baseRef.time.push_back(baseRef.time.back() + dt);

    // Express command in world
    const auto commandedLinearVelocityInWorld =
        velocityCommand2dInWorld(command.headingVelocity, command.lateralVelocity, baseRef.yaw.back() + 0.5 * dt * command.yawRate);

    // Advance position
    baseRef.positionInWorld.push_back(baseRef.positionInWorld.back() + dt * commandedLinearVelocityInWorld);

    // Advance orientation
    baseRef.yaw.push_back(baseRef.yaw.back() + dt * command.yawRate);
  }

  return baseRef;
}

Base2dReferenceTrajectory generate2DExtrapolatedBaseReferenceBeta(const BaseReferenceHorizon& horizon, const BaseReferenceState& initialState,
                                                              const BaseReferenceCommandBeta& command) {
  const double dt = horizon.dt;

  Base2dReferenceTrajectory baseRef;
  baseRef.time.reserve(horizon.N);
  baseRef.yaw.reserve(horizon.N);
  baseRef.positionInWorld.reserve(horizon.N);
  baseRef.time.push_back(initialState.t0);

  // Project position and orientation to horizontal plane
  baseRef.positionInWorld.emplace_back(initialState.positionInWorld.x(), initialState.positionInWorld.y());
  baseRef.yaw.emplace_back(alignDesiredOrientationToTerrain(initialState.eulerXyz, TerrainPlane()).z());

  double yawRate = command.dyaw / command.t_total;
  double headingVelocity, lateralVelocity, headingPosition, lateralPosition;
  double t_acc_x = (command.t_total - sqrt(command.t_total * command.t_total - 4 * std::abs(command.dx) / command.acc)) / 2;

  int signx = command.dx / std::abs(command.dx);
  int signy = command.dy / std::abs(command.dy);

  for (int k = 1; k < horizon.N; ++k) {
    double t = dt * (k - 1);
    baseRef.time.push_back(baseRef.time.back() + dt);

    if(t <= t_acc_x) {
      headingVelocity = command.acc * t;
      headingPosition = 0.5 * command.acc * t * t;
    }
    else if(t >= (command.t_total - t_acc_x)) {
      headingVelocity = command.acc * (command.t_total - t);
      headingPosition = std::abs(command.dx) - 0.5 * command.acc * (command.t_total - t) * (command.t_total - t);
    }
    else {
      headingVelocity = command.acc * t_acc_x;
      headingPosition = 0.5 * command.acc * t_acc_x * t_acc_x + command.acc * t_acc_x * (t - t_acc_x);
    }

    double t_acc_y = (command.t_total - sqrt(command.t_total * command.t_total - 4 * std::abs(command.dy) / command.acc)) / 2;

    if(t <= t_acc_y) {
      lateralVelocity = command.acc * t;
      lateralPosition = 0.5 * command.acc * t * t;
    }
    else if(t >= (command.t_total - t_acc_y)) {
      lateralVelocity = command.acc * (command.t_total - t);
      lateralPosition = std::abs(command.dy) - 0.5 * command.acc * (command.t_total - t) * (command.t_total - t);
    }
    else {
      lateralVelocity = command.acc * t_acc_y;
      lateralPosition = 0.5 * command.acc * t_acc_y * t_acc_y + command.acc * t_acc_y * (t - t_acc_y);
    }
    
    vector2_t positionInBase2d, initPostionInWorld2d;
    initPostionInWorld2d << initialState.positionInWorld.x(), initialState.positionInWorld.y();
    positionInBase2d << headingPosition * signx, lateralPosition * signy;
    rotateInPlace2d(positionInBase2d, baseRef.yaw[0]);

    // Advance position
    baseRef.positionInWorld.push_back(positionInBase2d + initPostionInWorld2d);

    // Advance orientation
    baseRef.yaw.push_back(baseRef.yaw.back() + dt * yawRate);
  }

  return baseRef;
}

BaseReferenceTrajectory generateExtrapolatedBaseReference(const BaseReferenceHorizon& horizon, const BaseReferenceState& initialState,
                                                          const BaseReferenceCommand& command, const TerrainPlane& projectedHeadingFrame) {
  auto reference2d = generate2DExtrapolatedBaseReference(horizon, initialState, command);

  BaseReferenceTrajectory baseRef;
  baseRef.time = std::move(reference2d.time);
  baseRef.eulerXyz.reserve(horizon.N);
  baseRef.positionInWorld.reserve(horizon.N);

  // Adapt poses
  for (int k = 0; k < horizon.N; ++k) {
    baseRef.positionInWorld.push_back(
        adaptDesiredPositionHeightToTerrain(reference2d.positionInWorld[k], projectedHeadingFrame, command.baseHeight));
    baseRef.eulerXyz.emplace_back(alignDesiredOrientationToTerrain({0.0, 0.0, reference2d.yaw[k]}, projectedHeadingFrame));
  }

  addVelocitiesFromFiniteDifference(baseRef);
  return baseRef;
}

BaseReferenceTrajectory generateExtrapolatedBaseReferenceBeta(const BaseReferenceHorizon& horizon, const BaseReferenceState& initialState,
                                                          const BaseReferenceCommandBeta& command, const TerrainPlane& projectedHeadingFrame) {
  auto reference2d = generate2DExtrapolatedBaseReferenceBeta(horizon, initialState, command);

  BaseReferenceTrajectory baseRef;
  baseRef.time = std::move(reference2d.time);
  baseRef.eulerXyz.reserve(horizon.N);
  baseRef.positionInWorld.reserve(horizon.N);

  // Adapt poses
  for (int k = 0; k < horizon.N; ++k) {
    baseRef.positionInWorld.push_back(
        adaptDesiredPositionHeightToTerrain(reference2d.positionInWorld[k], projectedHeadingFrame, command.baseHeight));
    baseRef.eulerXyz.emplace_back(alignDesiredOrientationToTerrain({0.0, 0.0, reference2d.yaw[k]}, projectedHeadingFrame));
  }

  addVelocitiesFromFiniteDifference(baseRef);
  return baseRef;
}

BaseReferenceTrajectory generateExtrapolatedBaseReference(const BaseReferenceHorizon& horizon, const BaseReferenceState& initialState,
                                                          const BaseReferenceCommand& command, const grid_map::GridMap& gridMap,
                                                          double nominalStanceWidthInHeading, double nominalStanceWidthLateral) {
  const auto& baseReferenceLayer = gridMap.get("smooth_planar");

  // Helper to get a projected heading frame derived from the terrain.
  auto getLocalHeadingFrame = [&](const vector2_t& baseXYPosition, scalar_t yaw) {
    vector2_t lfOffset(nominalStanceWidthInHeading / 2.0, nominalStanceWidthLateral / 2.0);
    vector2_t rfOffset(nominalStanceWidthInHeading / 2.0, -nominalStanceWidthLateral / 2.0);
    vector2_t lhOffset(-nominalStanceWidthInHeading / 2.0, nominalStanceWidthLateral / 2.0);
    vector2_t rhOffset(-nominalStanceWidthInHeading / 2.0, -nominalStanceWidthLateral / 2.0);
    // Rotate from heading to world frame
    rotateInPlace2d(lfOffset, yaw);
    rotateInPlace2d(rfOffset, yaw);
    rotateInPlace2d(lhOffset, yaw);
    rotateInPlace2d(rhOffset, yaw);
    // shift by base center
    lfOffset += baseXYPosition;
    rfOffset += baseXYPosition;
    lhOffset += baseXYPosition;
    rhOffset += baseXYPosition;

    auto interp = [&](const vector2_t& offset) -> vector3_t {
      auto projection = grid_map::lookup::projectToMapWithMargin(gridMap, grid_map::Position(offset.x(), offset.y()));

      try {
        auto z = gridMap.atPosition("smooth_planar", projection, grid_map::InterpolationMethods::INTER_NEAREST);
        return vector3_t(offset.x(), offset.y(), z);
      } catch (std::out_of_range& e) {
        double interp = gridMap.getResolution() / (projection - gridMap.getPosition()).norm();
        projection = (1.0 - interp) * projection + interp * gridMap.getPosition();
        auto z = gridMap.atPosition("smooth_planar", projection, grid_map::InterpolationMethods::INTER_NEAREST);
        return vector3_t(offset.x(), offset.y(), z);
      }
    };

    vector3_t lfVerticalProjection = interp(lfOffset);
    vector3_t rfVerticalProjection = interp(rfOffset);
    vector3_t lhVerticalProjection = interp(lhOffset);
    vector3_t rhVerticalProjection = interp(rhOffset);

    const auto normalAndPosition = estimatePlane({lfVerticalProjection, rfVerticalProjection, lhVerticalProjection, rhVerticalProjection});

    TerrainPlane terrainPlane(normalAndPosition.position, orientationWorldToTerrainFromSurfaceNormalInWorld(normalAndPosition.normal));
    return getProjectedHeadingFrame({0.0, 0.0, yaw}, terrainPlane);
  };

  auto reference2d = generate2DExtrapolatedBaseReference(horizon, initialState, command);

  BaseReferenceTrajectory baseRef;
  baseRef.time = std::move(reference2d.time);
  baseRef.eulerXyz.reserve(horizon.N);
  baseRef.positionInWorld.reserve(horizon.N);

  // Adapt poses
  for (int k = 0; k < horizon.N; ++k) {
    const auto projectedHeadingFrame = getLocalHeadingFrame(reference2d.positionInWorld[k], reference2d.yaw[k]);

    baseRef.positionInWorld.push_back(
        adaptDesiredPositionHeightToTerrain(reference2d.positionInWorld[k], projectedHeadingFrame, command.baseHeight));
    baseRef.eulerXyz.emplace_back(alignDesiredOrientationToTerrain({0.0, 0.0, reference2d.yaw[k]}, projectedHeadingFrame));
  }

  addVelocitiesFromFiniteDifference(baseRef);
  return baseRef;
}

BaseReferenceTrajectory generateExtrapolatedBaseReference(const BaseReferenceHorizon& horizon, const BaseReferenceState& initialState,
                                                          const BaseReferenceCommand& command, const grid_map::GridMap& gridMap) {
  const auto& baseReferenceLayer = gridMap.get("smooth_planar");

  // Helper to get a projected heading frame derived from the terrain.
  auto interp = [&](const vector2_t& offset) -> vector3_t {
    auto projection = grid_map::lookup::projectToMapWithMargin(gridMap, grid_map::Position(offset.x(), offset.y()));

    try {
      auto z = gridMap.atPosition("smooth_planar", projection, grid_map::InterpolationMethods::INTER_NEAREST);
      return vector3_t(offset.x(), offset.y(), z);
    } catch (std::out_of_range& e) {
      double interp = gridMap.getResolution() / (projection - gridMap.getPosition()).norm();
      projection = (1.0 - interp) * projection + interp * gridMap.getPosition();
      auto z = gridMap.atPosition("smooth_planar", projection, grid_map::InterpolationMethods::INTER_NEAREST);
      return vector3_t(offset.x(), offset.y(), z);
    }
  };

  auto reference2d = generate2DExtrapolatedBaseReference(horizon, initialState, command);

  BaseReferenceTrajectory baseRef;
  baseRef.time = std::move(reference2d.time);
  baseRef.eulerXyz.reserve(horizon.N);
  baseRef.positionInWorld.reserve(horizon.N);

  // Adapt poses
  for (int k = 0; k < horizon.N; ++k) {
    vector3_t baseVerticalProjection = interp(reference2d.positionInWorld[k]);
    baseVerticalProjection[2] += command.baseHeight;

    baseRef.positionInWorld.push_back(baseVerticalProjection);                                          // 躯干高度=地形高度+期望高度
    baseRef.eulerXyz.emplace_back(Eigen::Vector3d{0.0, 0.0, reference2d.yaw[k]});                  // 躯干姿态不随地形变化
  }

  addVelocitiesFromFiniteDifference(baseRef);
  return baseRef;
}

BaseReferenceTrajectory generateExtrapolatedBaseReferenceBeta(const BaseReferenceHorizon& horizon, const BaseReferenceState& initialState,
                                                          const BaseReferenceCommandBeta& command, const grid_map::GridMap& gridMap) {
  const auto& baseReferenceLayer = gridMap.get("smooth_planar");

  // Helper to get a projected heading frame derived from the terrain.
  auto interp = [&](const vector2_t& offset) -> vector3_t {
    auto projection = grid_map::lookup::projectToMapWithMargin(gridMap, grid_map::Position(offset.x(), offset.y()));

    try {
      auto z = gridMap.atPosition("smooth_planar", projection, grid_map::InterpolationMethods::INTER_NEAREST);
      return vector3_t(offset.x(), offset.y(), z);
    } catch (std::out_of_range& e) {
      double interp = gridMap.getResolution() / (projection - gridMap.getPosition()).norm();
      projection = (1.0 - interp) * projection + interp * gridMap.getPosition();
      auto z = gridMap.atPosition("smooth_planar", projection, grid_map::InterpolationMethods::INTER_NEAREST);
      return vector3_t(offset.x(), offset.y(), z);
    }
  };

  auto reference2d = generate2DExtrapolatedBaseReferenceBeta(horizon, initialState, command);

  BaseReferenceTrajectory baseRef;
  baseRef.time = std::move(reference2d.time);
  baseRef.eulerXyz.reserve(horizon.N);
  baseRef.positionInWorld.reserve(horizon.N);

  // Adapt poses
  for (int k = 0; k < horizon.N; ++k) {
    vector3_t baseVerticalProjection = interp(reference2d.positionInWorld[k]);
    baseVerticalProjection[2] += command.baseHeight;

    baseRef.positionInWorld.push_back(baseVerticalProjection);                                          // 躯干高度=地形高度+期望高度
    baseRef.eulerXyz.emplace_back(Eigen::Vector3d{0.0, 0.0, reference2d.yaw[k]});                  // 躯干姿态不随地形变化
  }

  addVelocitiesFromFiniteDifference(baseRef);
  return baseRef;
}
}  // namespace switched_model