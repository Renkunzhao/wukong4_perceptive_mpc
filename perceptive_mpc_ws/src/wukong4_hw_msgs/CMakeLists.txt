cmake_minimum_required(VERSION 3.0.0)
project(wukong4_hw_msgs)

set(CATKIN_PACKAGE_DEPENDENCIES
  std_msgs
  ocs2_msgs
)

find_package(catkin REQUIRED COMPONENTS
  ${CATKIN_PACKAGE_DEPENDENCIES}
  message_generation
)

# Declare the message files to be built
add_message_files(DIRECTORY msg FILES
  motionTarget.msg
  gaitIndex.msg
)

# Actually generate the language-specific message and service files
generate_messages(DEPENDENCIES
  ${CATKIN_PACKAGE_DEPENDENCIES}
)

# Declare that this catkin package's runtime dependencies
catkin_package(CATKIN_DEPENDS
  ${CATKIN_PACKAGE_DEPENDENCIES}
  message_runtime
)
