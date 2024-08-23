/*
 * ModeSequence_HW_Quadruped.h
 *
 *  Created on: Oct 11, 2018
 *      Author: farbod
 */

#pragma once

#include <string>
#include <vector>

#include <ros/ros.h>

#include <ocs2_switched_model_interface/core/SwitchedModel.h>
#include <ocs2_switched_model_interface/logic/ModeSequenceTemplate.h>
#include <wukong4_hw_msgs/gaitIndex.h>

namespace switched_model {

/** This class implements ModeSequence communication using ROS. */
class ModeSequenceHW {
 public:
  ModeSequenceHW(ros::NodeHandle nodeHandle, const std::string& gaitFile, const std::string& robotName, bool verbose = false);

  /** Prints the command line interface and responds to user input. Function returns after one user input. */
  void getHWCommand();

 private:
  /** Prints the list of available gaits. */
  void printGaitList(const std::vector<std::string>& gaitList) const;

  /** Publishes the mode sequence template. */
  void publishModeSequenceTemplate(const ModeSequenceTemplate& modeSchedule);

  std::vector<std::string> gaitList_;
  std::map<std::string, ModeSequenceTemplate> gaitMap_;

  ros::Publisher modeSequenceTemplatePublisher_;

  void gaitIndexCallback(const wukong4_hw_msgs::gaitIndex& msg);
  ros::Subscriber gaitIndexSubscriber_;

  int gaitIndex_{-1};
  bool update{false};
};

}  // end of namespace switched_model
