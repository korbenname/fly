cmake_minimum_required(VERSION 3.8)


project(feikong)

find_package(ament_cmake REQUIRED)

find_package(rclcpp REQUIRED)

find_package(px4_msgs REQUIRED)

find_package(jikl_fc01_system REQUIRED)







add_executable(fc01_reader
    
  src/main.cpp
  src/fc01_reader.cpp
  




  )   
target_include_directories(fc01_reader PRIVATE
        include)



ament_target_dependencies(fc01_reader
    rclcpp
    px4_msgs
    )




install(TARGETS fc01_reader
    DESTINATION lib/${PROJECT_NAME}
)



add_executable(offboard_heartbeat src/offboard_heartbeat.cpp)
ament_target_dependencies(offboard_heartbeat rclcpp px4_msgs jikl_fc01_system)
install(TARGETS offboard_heartbeat DESTINATION lib/${PROJECT_NAME})







ament_package()

