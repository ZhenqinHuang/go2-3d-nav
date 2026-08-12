cmake_minimum_required(VERSION 3.5)
project(go2_3d_nav_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_scan_shadow_contract
    test/test_scan_shadow_contract.py)
  ament_add_pytest_test(test_scan_navigation_contract
    test/test_scan_navigation_contract.py)
endif()

ament_package()
