//
// Created by rgrandia on 05.10.21.
//

#include "ocs2_anymal_commands/LoadMotions.h"

#include <ocs2_anymal_commands/TerrainAdaptation.h>
#include <ocs2_robotic_tools/common/RotationTransforms.h>
#include <ocs2_switched_model_interface/core/MotionPhaseDefinition.h>
#include <ocs2_switched_model_interface/core/Rotations.h>

namespace switched_model {

CsvData readCsv(const std::string& fileName) {
  CsvData result;

  // Create an input filestream
  std::ifstream myFile(fileName);
  std::string line;

  // Make sure the file is open
  if (!myFile.is_open() || myFile.bad()) {
    throw std::runtime_error("Could not open file: " + fileName);
  }

  {  // Read the column names
    if (std::getline(myFile, line)) {
      std::istringstream ss(line);

      std::string colname;
      // Extract each column name
      while (std::getline(ss, colname, ',')) {
        // Remove additional endline marker generated in python or windows.
        colname.erase(std::remove(colname.begin(), colname.end(), '\r'), colname.end());

        result.header.push_back(colname);
        ss >> std::ws;  // remove white space
      }
    }
  }
  const size_t numCols = result.header.size();

  while (std::getline(myFile, line)) {
    std::istringstream ss(line);
    result.data.emplace_back(vector_t::Zero(numCols));

    int colIdx = 0;
    scalar_t val;
    while (ss >> val) {
      // Add current value to the right column
      result.data.back()[colIdx] = val;
      colIdx++;

      // If the next token is a comma, ignore it and move on
      if (ss.peek() == ',') {
        ss.ignore();
        ss >> std::ws;  // remove white space
      }
    }
  }

  myFile.close();

  return result;
}

std::pair<ocs2::TargetTrajectories, Gait> readMotion(const CsvData& csvData, scalar_t dt) {
  verifyHeader(csvData.header);

  const auto numDataPoints = csvData.data.size();
  const scalar_t t0 = csvData.data.front()[0];
  const scalar_t duration = csvData.data.back()[0] - t0;

  const auto getMode = [](const vector_t dataLine) -> size_t {
    const contact_flag_t contactFlags{dataLine[1] > 0.5, dataLine[2] > 0.5};
    return stanceLeg2ModeNumber(contactFlags);
  };

  ocs2::TargetTrajectories targetTrajectories;
  targetTrajectories.timeTrajectory.reserve(numDataPoints);
  targetTrajectories.stateTrajectory.reserve(numDataPoints);
  targetTrajectories.inputTrajectory.reserve(numDataPoints);

  Gait gait;
  gait.duration = duration;
  gait.modeSequence.push_back(getMode(csvData.data.front()));
  for (const auto& dataLine : csvData.data) {
    const scalar_t t = dataLine[0];

    // Extend gait if the mode changes
    const size_t mode = getMode(dataLine);
    if (mode != gait.modeSequence.back()) {
      gait.eventPhases.push_back((t - t0) / duration);
      gait.modeSequence.push_back(mode);
    } else {
      // Drop a point if dt is smaller than desired
      if (!targetTrajectories.empty() && t < targetTrajectories.timeTrajectory.back() + dt) {
        continue;
      }
    }

    // Time trajectory
    targetTrajectories.timeTrajectory.push_back(t);

    // Read the test of the line
    size_t colId = 3;  // after time and 2 contact flags
    const vector3_t basePositionInWorld = dataLine.segment(colId, 3);
    colId += 3;
    const Eigen::Quaterniond quaternion =
        Eigen::Quaterniond(dataLine[colId], dataLine[colId + 1], dataLine[colId + 2], dataLine[colId + 3]).normalized();
    colId += 4;
    const vector3_t baseLinearvelocityInBase = dataLine.segment(colId, 3);
    colId += 3;
    const vector3_t baseAngularvelocityInBase = dataLine.segment(colId, 3);
    colId += 3;
    const joint_coordinate_t jointPositions = dataLine.segment(colId, JOINT_COORDINATE_SIZE);
    colId += JOINT_COORDINATE_SIZE;
    const joint_coordinate_t jointVelocities = dataLine.segment(colId, JOINT_COORDINATE_SIZE);
    colId += JOINT_COORDINATE_SIZE;
    const vector_t contactForces = dataLine.segment(colId, 6 * NUM_CONTACT_POINTS);
    colId += 6 * NUM_CONTACT_POINTS;

    // Convert orientation to ocs2 convention
    auto newOrientation = eulerAnglesFromQuaternionBaseToOrigin(quaternion);
    ocs2::makeEulerAnglesUnique(newOrientation);
    const auto prevYaw = targetTrajectories.stateTrajectory.empty() ? 0.0 : targetTrajectories.stateTrajectory.back()[2];
    const auto newYaw = ocs2::moduloAngleWithReference(newOrientation[2], prevYaw);
    const vector3_t eulerXYZ(newOrientation[0], newOrientation[1], newYaw);
    const matrix3_t o_R_b = rotationMatrixBaseToOrigin(eulerXYZ);

    assert(o_R_b.isApprox(quaternion.toRotationMatrix()));

    vector_t contactForcesInBase(6 * NUM_CONTACT_POINTS);
    for (size_t i = 0; i < NUM_CONTACT_POINTS; i++) {
      contactForcesInBase.segment<3>(6 * i) = o_R_b.transpose() * contactForces.segment<3>(6 * i);
      contactForcesInBase.segment<3>(6 * i + 3) = o_R_b.transpose() * contactForces.segment<3>(6 * i + 3);
    }

    // State trajectory
    targetTrajectories.stateTrajectory.push_back(vector_t(STATE_DIM));
    targetTrajectories.stateTrajectory.back() << eulerXYZ, basePositionInWorld, baseAngularvelocityInBase, baseLinearvelocityInBase,
        jointPositions;

    // Input trajectory
    targetTrajectories.inputTrajectory.push_back(vector_t(INPUT_DIM));
    targetTrajectories.inputTrajectory.back() << contactForcesInBase, jointVelocities;
  }
  return {targetTrajectories, gait};
}

void verifyHeader(const std::vector<std::string>& provided) {
  const std::vector<std::string> expectedHeader = {"time",
                                                   "contactflag_L",
                                                   "contactflag_R",
                                                   "base_positionInWorld_x",
                                                   "base_positionInWorld_y",
                                                   "base_positionInWorld_z",
                                                   "base_quaternion_w",
                                                   "base_quaternion_x",
                                                   "base_quaternion_y",
                                                   "base_quaternion_z",
                                                   "base_linearvelocityInBase_x",
                                                   "base_linearvelocityInBase_y",
                                                   "base_linearvelocityInBase_z",
                                                   "base_angularvelocityInBase_x",
                                                   "base_angularvelocityInBase_y",
                                                   "base_angularvelocityInBase_z",
                                                   "jointAngle_L_Hip_Z",
                                                   "jointAngle_L_Hip_X",
                                                   "jointAngle_L_Hip_Y",
                                                   "jointAngle_L_Knee",
                                                   "jointAngle_L_Ankle_Y",
                                                   "jointAngle_L_Ankle_X",
                                                   "jointAngle_R_Hip_Z",
                                                   "jointAngle_R_Hip_X",
                                                   "jointAngle_R_Hip_Y",
                                                   "jointAngle_R_Knee",
                                                   "jointAngle_R_Ankle_Y",
                                                   "jointAngle_R_Ankle_X",
                                                   "jointVelocity_L_Hip_Z",
                                                   "jointVelocity_L_Hip_X",
                                                   "jointVelocity_L_Hip_Y",
                                                   "jointVelocity_L_Knee",
                                                   "jointVelocity_L_Ankle_Y",
                                                   "jointVelocity_L_Ankle_X",
                                                   "jointVelocity_R_Hip_Z",
                                                   "jointVelocity_R_Hip_X",
                                                   "jointVelocity_R_Hip_Y",
                                                   "jointVelocity_R_Knee",
                                                   "jointVelocity_R_Ankle_Y",
                                                   "jointVelocity_R_Ankle_X",
                                                   "contactForcesInWorld_L_torque_x",
                                                   "contactForcesInWorld_L_torque_y",
                                                   "contactForcesInWorld_L_torque_z",
                                                   "contactForcesInWorld_L_fx",
                                                   "contactForcesInWorld_L_fy",
                                                   "contactForcesInWorld_L_fz",
                                                   "contactForcesInWorld_R_torque_x",
                                                   "contactForcesInWorld_R_torque_y",
                                                   "contactForcesInWorld_R_torque_z",
                                                   "contactForcesInWorld_R_fx",
                                                   "contactForcesInWorld_R_fy",
                                                   "contactForcesInWorld_R_fz"};
  verifyHeaderImpl(expectedHeader, provided);
}

std::pair<ocs2::TargetTrajectories, Gait> readCartesianMotion(const CsvData& csvData, scalar_t dt) {
  verifyCartesianHeader(csvData.header);

  const auto numDataPoints = csvData.data.size();
  const scalar_t t0 = csvData.data.front()[0];
  const scalar_t duration = csvData.data.back()[0] - t0;

  const auto getMode = [](const vector_t dataLine) -> size_t {
    const contact_flag_t contactFlags{dataLine[1] > 0.5, dataLine[2] > 0.5};
    return stanceLeg2ModeNumber(contactFlags);
  };

  ocs2::TargetTrajectories targetTrajectories;
  targetTrajectories.timeTrajectory.reserve(numDataPoints);
  targetTrajectories.stateTrajectory.reserve(numDataPoints);
  targetTrajectories.inputTrajectory.reserve(numDataPoints);

  Gait gait;
  gait.duration = duration;
  gait.modeSequence.push_back(getMode(csvData.data.front()));
  for (const auto& dataLine : csvData.data) {
    const scalar_t t = dataLine[0];

    // Extend gait if the mode changes
    const size_t mode = getMode(dataLine);
    if (mode != gait.modeSequence.back()) {
      gait.eventPhases.push_back((t - t0) / duration);
      gait.modeSequence.push_back(mode);
    } else {
      // Drop a point if dt is smaller than desired
      if (!targetTrajectories.empty() && t < targetTrajectories.timeTrajectory.back() + dt) {
        continue;
      }
    }

    // Time trajectory
    targetTrajectories.timeTrajectory.push_back(t);

    // Read the test of the line
    size_t colId = 3;  // after time and 2 contact flags
    const vector3_t basePositionInWorld = dataLine.segment(colId, 3);
    colId += 3;
    const Eigen::Quaterniond quaternion =
        Eigen::Quaterniond(dataLine[colId], dataLine[colId + 1], dataLine[colId + 2], dataLine[colId + 3]).normalized();
    colId += 4;
    const vector3_t baseLinearvelocityInBase = dataLine.segment(colId, 3);
    colId += 3;
    const vector3_t baseAngularvelocityInBase = dataLine.segment(colId, 3);
    colId += 3;
    const auto feetPositions = dataLine.segment(colId, 6 * NUM_CONTACT_POINTS);
    colId += 6 * NUM_CONTACT_POINTS;
    const auto feetVelocities = dataLine.segment(colId, 6 * NUM_CONTACT_POINTS);
    colId += 6 * NUM_CONTACT_POINTS;
    const vector_t contactForces = dataLine.segment(colId, 6 * NUM_CONTACT_POINTS);
    colId += 6 * NUM_CONTACT_POINTS;

    // Convert orientation to ocs2 convention
    auto newOrientation = eulerAnglesFromQuaternionBaseToOrigin(quaternion);
    ocs2::makeEulerAnglesUnique(newOrientation);
    const auto prevYaw = targetTrajectories.stateTrajectory.empty() ? 0.0 : targetTrajectories.stateTrajectory.back()[2];
    const auto newYaw = ocs2::moduloAngleWithReference(newOrientation[2], prevYaw);
    const vector3_t eulerXYZ(newOrientation[0], newOrientation[1], newYaw);
    const matrix3_t o_R_b = rotationMatrixBaseToOrigin(eulerXYZ);

    assert(o_R_b.isApprox(quaternion.toRotationMatrix()));

    vector_t contactForcesInBase(6 * NUM_CONTACT_POINTS);
    for (size_t i = 0; i < NUM_CONTACT_POINTS; i++) {
      contactForcesInBase.segment<3>(6 * i) = o_R_b.transpose() * contactForces.segment<3>(6 * i);
      contactForcesInBase.segment<3>(6 * i + 3) = o_R_b.transpose() * contactForces.segment<3>(6 * i + 3);
    }

    // State trajectory
    targetTrajectories.stateTrajectory.push_back(vector_t(2 * BASE_COORDINATE_SIZE + 12 * NUM_CONTACT_POINTS));
    targetTrajectories.stateTrajectory.back() << eulerXYZ, basePositionInWorld, baseAngularvelocityInBase, baseLinearvelocityInBase,
        feetPositions, feetVelocities;

    // Input trajectory
    targetTrajectories.inputTrajectory.push_back(vector_t(6 * NUM_CONTACT_POINTS));
    targetTrajectories.inputTrajectory.back() << contactForcesInBase;
  }
  return {targetTrajectories, gait};
}

void verifyCartesianHeader(const std::vector<std::string>& provided) {
  const std::vector<std::string> expectedHeader = {"time",
                                                   "contactflag_L",
                                                   "contactflag_R",
                                                   "base_positionInWorld_x",
                                                   "base_positionInWorld_y",
                                                   "base_positionInWorld_z",
                                                   "base_quaternion_w",
                                                   "base_quaternion_x",
                                                   "base_quaternion_y",
                                                   "base_quaternion_z",
                                                   "base_linearvelocityInBase_x",
                                                   "base_linearvelocityInBase_y",
                                                   "base_linearvelocityInBase_z",
                                                   "base_angularvelocityInBase_x",
                                                   "base_angularvelocityInBase_y",
                                                   "base_angularvelocityInBase_z",
                                                   "footPositionInWorld_L_roll",
                                                   "footPositionInWorld_L_pitch",
                                                   "footPositionInWorld_L_yaw",
                                                   "footPositionInWorld_L_x",
                                                   "footPositionInWorld_L_y",
                                                   "footPositionInWorld_L_z",
                                                   "footPositionInWorld_R_roll",
                                                   "footPositionInWorld_R_pitch",
                                                   "footPositionInWorld_R_yaw",
                                                   "footPositionInWorld_R_x",
                                                   "footPositionInWorld_R_y",
                                                   "footPositionInWorld_R_z",
                                                   "footVelocityInWorld_L_wx",
                                                   "footVelocityInWorld_L_wy",
                                                   "footVelocityInWorld_L_wz",
                                                   "footVelocityInWorld_L_x",
                                                   "footVelocityInWorld_L_y",
                                                   "footVelocityInWorld_L_z",
                                                   "footVelocityInWorld_R_wx",
                                                   "footVelocityInWorld_R_wy",
                                                   "footVelocityInWorld_R_wz",
                                                   "footVelocityInWorld_R_x",
                                                   "footVelocityInWorld_R_y",
                                                   "footVelocityInWorld_R_z",
                                                   "contactForcesInWorld_L_torque_x",
                                                   "contactForcesInWorld_L_torque_y",
                                                   "contactForcesInWorld_L_torque_z",
                                                   "contactForcesInWorld_L_fx",
                                                   "contactForcesInWorld_L_fy",
                                                   "contactForcesInWorld_L_fz",
                                                   "contactForcesInWorld_R_torque_x",
                                                   "contactForcesInWorld_R_torque_y",
                                                   "contactForcesInWorld_R_torque_z",
                                                   "contactForcesInWorld_R_fx",
                                                   "contactForcesInWorld_R_fy",
                                                   "contactForcesInWorld_R_fz"};
  verifyHeaderImpl(expectedHeader, provided);
}

void verifyHeaderImpl(const std::vector<std::string>& expected, const std::vector<std::string>& provided) {
  // Check header
  if (provided.size() != expected.size()) {
    throw std::runtime_error("Incorrect amount of columns. Expected: " + std::to_string(expected.size()) + ", but got " +
                             std::to_string(provided.size()));
  }
  for (size_t i = 0; i < expected.size(); ++i) {
    if (provided[i] != expected[i]) {
      throw std::runtime_error("Incorrect header of column " + std::to_string(i) + ", expected: " + expected[i] + ", but got " +
                               provided[i]);
    }
  }
}

}  // namespace switched_model