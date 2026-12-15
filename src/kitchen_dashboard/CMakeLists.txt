cmake_minimum_required(VERSION 3.16)
project(kitchen_dashboard)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Qt5 5.12 REQUIRED COMPONENTS Core Gui Qml Quick)

qt5_wrap_cpp(dashboard_moc include/Dashboard.hh)

add_executable(kitchen_dashboard
  src/Dashboard.cc
  include/Dashboard.hh
  Dashboard.qrc
  ${dashboard_moc}
)
target_include_directories(kitchen_dashboard PRIVATE include)
target_link_libraries(kitchen_dashboard
  Qt5::Core
  Qt5::Gui
  Qt5::Qml
  Qt5::Quick
)
ament_target_dependencies(kitchen_dashboard rclcpp std_msgs)

install(TARGETS kitchen_dashboard DESTINATION lib/${PROJECT_NAME})

ament_package()