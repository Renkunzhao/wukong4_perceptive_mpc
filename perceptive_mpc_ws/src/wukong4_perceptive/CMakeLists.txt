cmake_minimum_required(VERSION 3.0.2)
project(wukong4_perceptive)

# Generate compile_commands.json for clang tools
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(SIM "Use raisim backend as physics" ON)

if (DEFINED SIM)
    message(STATUS "Using raisim: " ${SIM})
    add_definitions(-DUSE_SIM=\"${SIM}\")
else ()
    message(STATUS "Using Real robot backend by default.")
endif ()

set(CATKIN_PACKAGE_DEPENDENCIES
  rospack
  wukong4_hw_ros
  ocs2_raisim_ros
  ocs2_anymal_mpc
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
)

# StateMachineController controller
add_executable(${PROJECT_NAME}_mrt 
  src/Wukong4PerceptiveMrtNode.cpp
)
add_dependencies(${PROJECT_NAME}_mrt
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)
target_link_libraries(${PROJECT_NAME}_mrt -lstdc++ -lpthread -lm -lrt -ldl)
target_link_libraries(${PROJECT_NAME}_mrt
  ${catkin_LIBRARIES}
  yaml-cpp
)
target_compile_options(${PROJECT_NAME}_mrt PRIVATE ${OCS2_CXX_FLAGS})

#############
## Install ##
#############

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

install(TARGETS  
  ${PROJECT_NAME}_mrt
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config launch terrain
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

