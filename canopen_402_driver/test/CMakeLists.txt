ament_add_gtest(test_driver_component
test_driver_component.cpp
)
ament_target_dependencies(test_driver_component
  ${dependencies}
)
target_include_directories(test_driver_component PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/
)

ament_add_gtest(test_command_session test_command_session.cpp)
ament_add_gtest(test_mode_support test_mode_support.cpp)
target_include_directories(test_mode_support PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../include/)
ament_target_dependencies(test_command_session ${dependencies})
target_include_directories(test_command_session PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/../include/)

target_link_libraries(test_command_session lely_motion_controller_bridge)
ament_add_gtest(test_managed_commands test_managed_commands.cpp)
ament_target_dependencies(test_managed_commands ${dependencies})
target_include_directories(test_managed_commands PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../include/)
target_link_libraries(test_managed_commands node_canopen_cia402_driver)
ament_add_gtest(test_position_trajectory test_position_trajectory.cpp)
target_include_directories(test_position_trajectory PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../include/)
