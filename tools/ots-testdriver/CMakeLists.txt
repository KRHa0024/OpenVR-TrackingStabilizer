# The SteamVR debug environment (scripts/steamvr-debug.ps1): virtual devices and a checker. Not released.
set(OPENVR_DIR ${PROJECT_SOURCE_DIR}/external/openvr)

add_library(driver_ots_test SHARED TestDriver.cpp Scenario.h)
target_include_directories(driver_ots_test SYSTEM PRIVATE ${OPENVR_DIR}/headers)
target_link_libraries(driver_ots_test PRIVATE ots_common)
set(OTS_TEST_PACKAGE ${CMAKE_BINARY_DIR}/package-test/ots_test)
add_custom_command(TARGET driver_ots_test POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E copy_directory ${CMAKE_CURRENT_SOURCE_DIR}/package ${OTS_TEST_PACKAGE}
  COMMAND ${CMAKE_COMMAND} -E make_directory ${OTS_TEST_PACKAGE}/bin/win64
  COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_FILE:driver_ots_test> ${OTS_TEST_PACKAGE}/bin/win64/)

add_executable(ots-vrcheck Check.cpp Scenario.h)
target_include_directories(ots-vrcheck SYSTEM PRIVATE ${OPENVR_DIR}/headers)
target_link_libraries(ots-vrcheck PRIVATE ots_common ${OPENVR_DIR}/lib/win64/openvr_api.lib winmm)
add_custom_command(TARGET ots-vrcheck POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E copy_if_different ${OPENVR_DIR}/bin/win64/openvr_api.dll $<TARGET_FILE_DIR:ots-vrcheck>)
