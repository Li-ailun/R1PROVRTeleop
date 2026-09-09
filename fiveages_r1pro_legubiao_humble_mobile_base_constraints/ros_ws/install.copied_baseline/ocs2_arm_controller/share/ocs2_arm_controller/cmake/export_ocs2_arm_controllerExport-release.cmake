#----------------------------------------------------------------
# Generated CMake target import file for configuration "Release".
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "ocs2_arm_controller::ocs2_arm_controller" for configuration "Release"
set_property(TARGET ocs2_arm_controller::ocs2_arm_controller APPEND PROPERTY IMPORTED_CONFIGURATIONS RELEASE)
set_target_properties(ocs2_arm_controller::ocs2_arm_controller PROPERTIES
  IMPORTED_LOCATION_RELEASE "${_IMPORT_PREFIX}/lib/ocs2_arm_controller/libocs2_arm_controller.so"
  IMPORTED_SONAME_RELEASE "libocs2_arm_controller.so"
  )

list(APPEND _IMPORT_CHECK_TARGETS ocs2_arm_controller::ocs2_arm_controller )
list(APPEND _IMPORT_CHECK_FILES_FOR_ocs2_arm_controller::ocs2_arm_controller "${_IMPORT_PREFIX}/lib/ocs2_arm_controller/libocs2_arm_controller.so" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)
