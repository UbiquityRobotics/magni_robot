cmake_minimum_required(VERSION 3.8)
project(magni_description)

find_package(ament_cmake REQUIRED)

# Export share/ to GZ_SIM_RESOURCE_PATH natively so Gazebo Harmonic resolves package:// URIs
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/magni_description.dsv.in")

install(DIRECTORY
  config
  launch
  meshes
  DESTINATION share/${PROJECT_NAME}/
)

install(DIRECTORY
  urdf/
  DESTINATION share/${PROJECT_NAME}/urdf
  FILES_MATCHING PATTERN "*.*"
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_urdf_contracts
    test/test_urdf_contracts.py
    TIMEOUT 120
  )
endif()

ament_package()
