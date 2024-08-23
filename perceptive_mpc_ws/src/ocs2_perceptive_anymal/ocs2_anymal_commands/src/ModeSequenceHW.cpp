//
// Created by rgrandia on 18.03.20.
//

#include "ocs2_anymal_commands/ModeSequenceHW.h"

#include <ocs2_core/misc/CommandLine.h>
#include <ocs2_core/misc/LoadData.h>

#include <ocs2_msgs/mode_schedule.h>

namespace switched_model {

ModeSequenceHW::ModeSequenceHW(ros::NodeHandle nodeHandle, const std::string& gaitFile, const std::string& robotName,
                                           bool verbose) {
  ROS_INFO_STREAM(robotName + "_mpc_mode_schedule node is setting up ...");
  ocs2::loadData::loadStdVector(gaitFile, "list", gaitList_, verbose);

  modeSequenceTemplatePublisher_ = nodeHandle.advertise<ocs2_msgs::mode_schedule>(robotName + "_mpc_mode_schedule", 1, true);
  
  gaitIndexSubscriber_ = nodeHandle.subscribe("/wukong4_hw/gait_index", 1, &ModeSequenceHW::gaitIndexCallback, this);

  gaitMap_.clear();
  for (const auto& gaitName : gaitList_) {
    gaitMap_.insert({gaitName, loadModeSequenceTemplate(gaitFile, gaitName, verbose)});
  }
  ROS_INFO_STREAM(robotName + "_mpc_mode_schedule command node is ready.");
}

void ModeSequenceHW::getHWCommand() {
    ros::spinOnce();
    std::string gaitCommand = "";
    if(update){
      if(0 <= gaitIndex_ && gaitIndex_ <= gaitList_.size()){
        gaitCommand = gaitList_[gaitIndex_];
        std::cout<<"[ModeSequenceHW] gaitCommand: "<<gaitCommand<<std::endl;
      }
      else std::cerr<<"gait index out of range! Please enter in range("<<gaitList_.size()<<")"<<std::endl;
      update = false;
    }

    if (gaitCommand.empty()) {
      return;
    }

    // if (gaitCommand == "list") {
    //   printGaitList(gaitList_);
    //   return;
    // }

    try {
      ModeSequenceTemplate modeSequenceTemplate = gaitMap_.at(gaitCommand);
      publishModeSequenceTemplate(modeSequenceTemplate);
    } catch (const std::out_of_range& e) {
      std::cout << "Gait \"" << gaitCommand << "\" not found.\n";
      printGaitList(gaitList_);
    }
}

void ModeSequenceHW::printGaitList(const std::vector<std::string>& gaitList) const {
  std::cout << "List of available gaits:\n";
  size_t itr = 0;
  for (const auto& s : gaitList) {
    std::cout << "[" << itr++ << "]: " << s << "\n";
  }
  std::cout << std::endl;
}

void ModeSequenceHW::publishModeSequenceTemplate(const ModeSequenceTemplate& modeSchedule) {
  modeSequenceTemplatePublisher_.publish(createModeSequenceTemplateMsg(modeSchedule));
}

void ModeSequenceHW::gaitIndexCallback(const wukong4_hw_msgs::gaitIndex& msg){
  // std::lock_guard<std::mutex> lock(motionTargetMutex_);

  gaitIndex_ = msg.gaitIndex;
  update = true;
  std::cout<<"[ModeSequenceHW] gaitIndex: "<<gaitIndex_<<std::endl;

}
}  // namespace switched_model
