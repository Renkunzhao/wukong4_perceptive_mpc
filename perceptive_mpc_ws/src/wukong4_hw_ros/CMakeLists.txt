cmake_minimum_required(VERSION 3.0.2)
project(wukong4_hw_ros)

find_package(PCL 1.10 REQUIRED)

# Generate compile_commands.json for clang tools
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if (${SIMULATION})
    add_definitions(-DUSE_SIM=\"${SIMULATION}\")
endif ()

set(CATKIN_PACKAGE_DEPENDENCIES
  tf2_ros
  grid_map_ros
  convex_plane_decomposition_ros
  ocs2_ros_interfaces
  ocs2_raisim_ros
  wukong4_description
  wukong4_hw
  wukong4_hw_msgs
  wukong4_estimation
  wukong4_wbc
)

find_package(catkin REQUIRED COMPONENTS
  ${CATKIN_PACKAGE_DEPENDENCIES}
)

###################################
## catkin specific configuration ##
###################################

catkin_package(
  INCLUDE_DIRS
    include
    ${PCL_INCLUDE_DIRS}
  CATKIN_DEPENDS
    ${CATKIN_PACKAGE_DEPENDENCIES}
  LIBRARIES
    ${PROJECT_NAME}
)

###########
## Build ##
###########

# 获取 install/include/wukong4_hw 目录下所有子目录
file(GLOB WUKONG4_HW_INCLUDE_DIR_LIST "${CMAKE_INSTALL_PREFIX}/include/wukong4_hw/*")
set(WUKONG4_HW_INCLUDE_DIRS "")
foreach(dir ${WUKONG4_HW_INCLUDE_DIR_LIST})
  if(IS_DIRECTORY ${dir})
    list(APPEND WUKONG4_HW_INCLUDE_DIRS ${dir})
  endif()
endforeach()
# message(${WUKONG4_HW_INCLUDE_DIRS})

# Add directories for all targets
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${WUKONG4_HW_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)

# StateMachineController controller
add_library(${PROJECT_NAME} 
  src/MrtController.cpp
)
add_dependencies(${PROJECT_NAME}
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)
target_link_libraries(${PROJECT_NAME}
  ${catkin_LIBRARIES}
)
target_compile_options(${PROJECT_NAME} PRIVATE ${OCS2_CXX_FLAGS})

#############
## Install ##
#############

install(TARGETS ${PROJECT_NAME}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
)
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)
install(DIRECTORY config launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

