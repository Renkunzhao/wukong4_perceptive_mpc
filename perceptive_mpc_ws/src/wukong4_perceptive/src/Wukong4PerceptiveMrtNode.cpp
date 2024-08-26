#include <wukong4_hw_ros/MrtController.h>

#include <iostream>
#include <thread>
#include <memory>
#include <csignal>

#include <manager.h>              //管理线程
#include <motor/motor.h>          //电机线程
#include <sensor/sensor.h>        //IMU线程

#ifdef USE_SIM
  #include <sensor/gyro_unit.h>       //IMU数据处理
  #include <RaisimManager.h>
  #include <wukong4_hw_ros/simulator/RaisimManagerRos.h>
#endif

#include "wukong4_perceptive/PerceptiveMrtInterface.h"

using namespace std;
CentroidalModel::MrtController* ctrl{nullptr};
Manager* manager{nullptr};

void signal_callback_handler(int signum) {
  printf("\nInterruped with SIGINT: %d\n", signum);
  if (ctrl!= nullptr) ctrl->stop();
  if (manager!= nullptr) manager->exit();
}

int main(int argc, char **argv, char **envp)
{
  /*
   * Load the robot specific problem specification
   */
  std::cout.precision(4);  // 设置精度为10位小数
  std::cout << std::fixed;  // 以固定点格式输出
  const std::string robotName = "anymal";

  // Initialize ros node
  ros::init(argc, argv, robotName + "_mrt");
  ros::NodeHandle nodeHandle;

  // find wukong4_hw
  std::string plotDir, wukong4HWPath, world_type;
  bool sensored;
  nodeHandle.getParam("/wukong4_hw/plotDir", plotDir);
  nodeHandle.getParam("/wukong4_hw/wukong4HWPath", wukong4HWPath);
  nodeHandle.getParam("/wukong4_hw/world_type", world_type);
  nodeHandle.param("/wukong4_hw/sensored", sensored, false);
  auto configFile = wukong4HWPath + "/config/config.yaml";
  YAML::Node sysCfg = YAML::LoadFile(configFile);
  sysCfg["world_type"] = world_type;
  sysCfg["sensored"] = sensored;

  signal(SIGINT, signal_callback_handler);
  auto interface = std::make_unique<CentroidalModel::PerceptiveMrtInterface>(nodeHandle);
  ctrl = new CentroidalModel::MrtController(robotName, nodeHandle, std::move(interface), sysCfg, wukong4HWPath);
  manager = new Manager(argc, argv, ctrl, sysCfg);
  manager->recorder_->setDefaultFileName(plotDir + "robot_record.csv");

#ifdef USE_SIM
  GyroUnit *gyroPtr = manager->getGyroPtr();
  shared_ptr<RobotMotorData> robot_data = manager->getRobotDataPtr();
  std::shared_ptr<RaisimManagerRos> simManager = std::make_shared<RaisimManagerRos>(nodeHandle, sysCfg, gyroPtr, robot_data);
  ctrl->setSimManager(simManager);
  std::cin.get();
#endif
  cout << "[Main] Establishing threads." << endl;

  thread keyboard_thread(&Manager::listenKeyboard, manager);
  thread joystick_thread(&Manager::listenJoystick, manager);

#ifndef USE_SIM
  std::cout << "[Main] Using Real robot comm.\n";
  thread ctrl_thread(MainMotor, manager);
  thread gyro_thread(SensorGyroUnit, manager);
#else
  std::cout << "[Main] Using Raisim backend.\n";
  thread world_thread(&RaisimManager::integrate, simManager);
  thread comm_thread(&RaisimManager::run, simManager);
  thread ctrl_thread(&Manager::runCtrlLoop, manager);

#endif

  ros::spin();
  ctrl_thread.join();

  if (manager->exit_code_<=0) manager->exit();
  printf("[Main] Execution finished, shutting down control process.");
  return 0;
}