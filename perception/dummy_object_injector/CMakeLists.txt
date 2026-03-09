cmake_minimum_required(VERSION 3.14)
project(dummy_object_injector)

find_package(autoware_cmake REQUIRED)
autoware_package()

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/dummy_object_injector_node.cpp
)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "dummy_object_injector::DummyObjectInjector"
  EXECUTABLE dummy_object_injector_node
)

ament_auto_package(
  INSTALL_TO_SHARE
    launch
)
