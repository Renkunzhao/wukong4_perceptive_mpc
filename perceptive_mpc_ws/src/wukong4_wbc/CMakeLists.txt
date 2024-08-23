cmake_minimum_required(VERSION 3.0.2)
project(wukong4_wbc)

set(CATKIN_PACKAGE_DEPENDENCIES
  ocs2_centroidal_model
  ocs2_pinocchio_interface
  ocs2_mpc
  ocs2_robotic_tools
)

find_package(catkin REQUIRED COMPONENTS
  ${CATKIN_PACKAGE_DEPENDENCIES}
)

find_package(Eigen3 REQUIRED)
find_package(osqp REQUIRED)
find_package(qpOASES REQUIRED)

###################################
## catkin specific configuration ##
###################################

catkin_package(
  INCLUDE_DIRS
    include
  CATKIN_DEPENDS
    ${CATKIN_PACKAGE_DEPENDENCIES}
  LIBRARIES
    ${PROJECT_NAME}
)

###########
## Build ##
###########

# Add directories for all targets
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

# wbc_controller
add_library(${PROJECT_NAME}
  src/QPSolver.cpp
  src/TSID_WBC.cpp
)

add_dependencies(${PROJECT_NAME}
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)
target_link_libraries(${PROJECT_NAME}
  ${catkin_LIBRARIES}
  osqp::osqp
  qpOASES
)
target_compile_options(${PROJECT_NAME} PRIVATE ${OCS2_CXX_FLAGS})

add_executable(qp_demo 
  src/qpSolverDemo.cpp
)
add_dependencies(qp_demo
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)
target_link_libraries(qp_demo -lstdc++ -lpthread -lm -lrt -ldl)
target_link_libraries(qp_demo
  ${catkin_LIBRARIES}
  yaml-cpp
  osqp::osqp
  qpOASES
)
target_compile_options(qp_demo PRIVATE ${OCS2_CXX_FLAGS})

#############
## Install ##
#############

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

install(TARGETS ${PROJECT_NAME}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
)

install(TARGETS qp_demo
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
