/*
 * TSID_WBC.h
 *
 *  Created on: 2024-3-27
 *      Author: Ren kunzhao
 */
#include <algorithm>
#include <limits>                             // For std::numeric_limits

#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/frames.hpp>

#include <ocs2_robotic_tools/common/RotationDerivativesTransforms.h>
#include <ocs2_pinocchio_interface/PinocchioInterface.h>
#include <ocs2_pinocchio_interface/PinocchioEndEffectorKinematics.h>
#include <ocs2_centroidal_model/CentroidalModelInfo.h>
#include <ocs2_centroidal_model/AccessHelperFunctions.h>
#include <ocs2_centroidal_model/ModelHelperFunctions.h>
#include <ocs2_centroidal_model/CentroidalModelPinocchioMapping.h>
#include <ocs2_centroidal_model/CentroidalModelRbdConversions.h>
#include <ocs2_mpc/SystemObservation.h>

#include "wukong4_wbc/QPSolver.h"

using namespace ocs2;
namespace pin = pinocchio;
using namespace Eigen;
using namespace centroidal_model;

class TSID_WBC{
  using Vector6d = Eigen::Matrix<double, 6, 1>;
  using Matrix6d = Eigen::Matrix<double, 6, 6>;
public:

  explicit TSID_WBC(PinocchioInterface pinocchioInterface, CentroidalModelInfo centroidalModelInfo,
                         const PinocchioEndEffectorKinematics& endEffectorKinematics);

  void loadSettings(const std::string& fileName, bool verbose);

  VectorXd update(const SystemObservation& currentObs, const SystemObservation& mpcPolicy, const SystemObservation& mpcNextPolicy,
                  const std::vector<bool>& contactFlag);

  VectorXd updateInv();

  ~TSID_WBC() = default;

private:
  PinocchioInterface pinocchioInterface_;
  const CentroidalModelInfo info_;
  CentroidalModelPinocchioMapping mapping_;
  CentroidalModelRbdConversions rbdConversions_;
  std::unique_ptr<PinocchioEndEffectorKinematics> eeKinematics_;

  SystemObservation currentObs_, mpcPolicy_, mpcNextPolicy_;
  VectorXd qCurrent_, dqCurrent_, qDesired_, dqDesired_;
  MatrixXd Mbase_, Mjoint_, Jbase_, dJbase_, JSwing_, dJSwing_, JSupport_, dJSupport_;
  VectorXd hbase_, hjoint_;

  Vector6d pBase_, dBase_, pSwing_, dSwing_;

  double frictionCoeff_, feetLength_, feetWidth_;
  MatrixXd frictionPyramic;
  VectorXd tauMin_, tauMax_;

  int numDecisionVars_, numContacts_;
  std::vector<bool> contactFlag_;
  MatrixXd ABase_, ASwing_, ALambda_, AEOM_, AContact_, DLambda_, DTau_;
  VectorXd bBase_, bSwing_, bLambda_, bEOM_, bContact_, lLambda_, uLambda_, lTau_, uTau_;
  VectorXd weightBase_, weightSwing_, weightLambda_;
  std::unique_ptr<QPSolver> qpSolver_;

  VectorXd tauWbc_, tauRnea_, tauInv_;

  int printNum_ = 0;
};
