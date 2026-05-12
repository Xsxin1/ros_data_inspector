cmake_minimum_required(VERSION 3.8)
project(ros_data_inspector)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTORCC ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_typesupport_cpp REQUIRED)
find_package(rosidl_typesupport_introspection_cpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Core Widgets Concurrent)
find_package(Qt5Charts QUIET)
find_package(Eigen3 REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(FFTW3 REQUIRED fftw3)

include_directories(
  include
  ${EIGEN3_INCLUDE_DIRS}
  ${FFTW3_INCLUDE_DIRS}
)

add_library(ros_data_inspector_lib
  src/core/time_series_buffer.cpp
  src/ros/message_field_introspector.cpp
  src/ros/workspace_environment.cpp
  src/ros/topic_discovery_service.cpp
  src/ros/ros_subscription_manager.cpp
  src/storage/csv_storage.cpp
  src/storage/json_storage.cpp
  src/analysis/statistics_analyzer.cpp
  src/analysis/fft_analyzer.cpp
  src/analysis/noise_distribution_analyzer.cpp
  src/analysis/outlier_detector.cpp
  src/analysis/sample_rate_estimator.cpp
  src/app/main_controller.cpp
  src/gui/histogram_chart_points.cpp
  src/gui/interactive_chart_view.cpp
  src/gui/realtime_chart_series.cpp
  src/gui/realtime_chart_window.cpp
  src/gui/save_feedback.cpp
  src/gui/main_window.cpp
)

ament_target_dependencies(ros_data_inspector_lib
  rclcpp
  rosidl_typesupport_cpp
  rosidl_typesupport_introspection_cpp
  std_msgs
  geometry_msgs
)

target_link_libraries(ros_data_inspector_lib
  Qt5::Core
  Qt5::Widgets
  Qt5::Concurrent
  ${FFTW3_LIBRARIES}
  ${CMAKE_DL_LIBS}
)

if(Qt5Charts_FOUND)
  target_link_libraries(ros_data_inspector_lib Qt5::Charts)
  target_compile_definitions(ros_data_inspector_lib PUBLIC ROBOT_DATA_TOOL_HAS_QTCHARTS)
endif()

add_executable(ros_data_inspector src/main.cpp)
target_link_libraries(ros_data_inspector ros_data_inspector_lib)
ament_target_dependencies(ros_data_inspector rclcpp)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_message_field_introspector
    test/test_message_field_introspector.cpp
  )
  target_link_libraries(test_message_field_introspector ros_data_inspector_lib)

  ament_add_gtest(test_workspace_environment
    test/test_workspace_environment.cpp
  )
  target_link_libraries(test_workspace_environment
    ros_data_inspector_lib
    ${CMAKE_DL_LIBS}
  )

  ament_add_gtest(test_main_controller
    test/test_main_controller.cpp
  )
  target_link_libraries(test_main_controller ros_data_inspector_lib)

  if(Qt5Charts_FOUND)
    ament_add_gtest(test_interactive_chart_view
      test/test_interactive_chart_view.cpp
    )
    target_link_libraries(test_interactive_chart_view
      ros_data_inspector_lib
      Qt5::Charts
      Qt5::Widgets
    )
  endif()

  ament_add_gtest(test_realtime_chart_window
    test/test_realtime_chart_window.cpp
  )
  target_link_libraries(test_realtime_chart_window ros_data_inspector_lib)

  ament_add_gtest(test_realtime_chart_series
    test/test_realtime_chart_series.cpp
  )
  target_link_libraries(test_realtime_chart_series ros_data_inspector_lib)

  ament_add_gtest(test_save_feedback
    test/test_save_feedback.cpp
  )
  target_link_libraries(test_save_feedback ros_data_inspector_lib)

  ament_add_gtest(test_time_series_buffer
    test/test_time_series_buffer.cpp
  )
  target_link_libraries(test_time_series_buffer ros_data_inspector_lib)

  ament_add_gtest(test_sample_rate_estimator
    test/test_sample_rate_estimator.cpp
  )
  target_link_libraries(test_sample_rate_estimator ros_data_inspector_lib)

  ament_add_gtest(test_noise_distribution_analyzer
    test/test_noise_distribution_analyzer.cpp
  )
  target_link_libraries(test_noise_distribution_analyzer ros_data_inspector_lib)

  ament_add_gtest(test_histogram_chart_points
    test/test_histogram_chart_points.cpp
  )
  target_link_libraries(test_histogram_chart_points ros_data_inspector_lib)
endif()

install(TARGETS
  ros_data_inspector_lib
  ros_data_inspector
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/
)

ament_package()
