//
// Created by rgrandia on 17.02.20.
//

#include <random>  // 包含随机数生成器和分布

#include "ocs2_quadruped_interface/QuadrupedDummyNode.h"

#include <ocs2_ros_interfaces/mrt/MRT_ROS_Dummy_Loop.h>
#include <ocs2_ros_interfaces/mrt/MRT_ROS_Interface.h>

#include <ocs2_switched_model_interface/core/MotionPhaseDefinition.h>

#include <ocs2_quadruped_interface/QuadrupedLogger.h>
#include <ocs2_quadruped_interface/QuadrupedVisualizer.h>

namespace switched_model {

class quadrupedDummyLoop : public ocs2::MRT_ROS_Dummy_Loop{
public:
    quadrupedDummyLoop(ocs2::MRT_ROS_Interface& mrt, scalar_t mrtDesiredFrequency, scalar_t mpcDesiredFrequency = -1) :
      ocs2::MRT_ROS_Dummy_Loop(mrt, mrtDesiredFrequency, mpcDesiredFrequency) {}

private:
  int impulseFreq=500, loopCnt=0;

  void modifyObservation(ocs2::SystemObservation& observation) override {
    loopCnt++;
    std::cout << "[quadrupedDummyLoop]: modifyObservation" << std::endl;
    // 
    // observation.state.segment(6,3).setZero();

    // 增加角速度噪声和突变
    std::mt19937 generator(std::random_device{}());
    std::uniform_real_distribution<double> distribution(-0.05, 0.05);
    if (loopCnt % impulseFreq == 0) {
      loopCnt = 0;
      // for(int i=6;i<9;i++) observation.state[i] += 5*distribution(generator);
    }
    else{
      // for(int i=6;i<9;i++) observation.state[i] += distribution(generator);
    }
  }
};

void quadrupedDummyNode(ros::NodeHandle& nodeHandle, const QuadrupedInterface& quadrupedInterface, const ocs2::RolloutBase* rolloutPtr,
                        double mrtDesiredFrequency, double mpcDesiredFrequency) {
  const std::string robotName = "anymal";

  // MRT
  ocs2::MRT_ROS_Interface mrt(robotName);
  if (rolloutPtr != nullptr) {
    mrt.initRollout(rolloutPtr);
  }
  mrt.launchNodes(nodeHandle);

  // Visualization
  auto visualizer = std::make_shared<switched_model::QuadrupedVisualizer>(
      quadrupedInterface.getKinematicModel(), quadrupedInterface.getJointNames(), quadrupedInterface.getBaseName(), nodeHandle);

  // Logging
  std::string logFileName = "/tmp/ocs2/QuadrupedDummyNodeLog.txt";
  auto logger = std::make_shared<switched_model::QuadrupedLogger>(logFileName, quadrupedInterface.getKinematicModel(),
                                                                  quadrupedInterface.getComModel());

  // Dummy MRT
  quadrupedDummyLoop dummySimulator(mrt, mrtDesiredFrequency, mpcDesiredFrequency);
  dummySimulator.subscribeObservers({visualizer, logger});

  // initial state
  ocs2::SystemObservation initObservation;
  initObservation.state = quadrupedInterface.getInitialState();
  initObservation.input = vector_t::Zero(INPUT_DIM);
  initObservation.mode = switched_model::ModeNumber::STANCE;

  // initial command
  const ocs2::TargetTrajectories initTargetTrajectories({0.0}, {initObservation.state}, {initObservation.input});

  // run dummy
  dummySimulator.run(initObservation, initTargetTrajectories);
}

}  // namespace switched_model
