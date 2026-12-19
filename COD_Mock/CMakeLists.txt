cmake_minimum_required(VERSION 3.8)
project(cod_mock)
find_package(ament_cmake REQUIRED)

install(PROGRAMS scripts/sender.py DESTINATION lib/${PROJECT_NAME} RENAME sender)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(mock_sender test/test_sender.py TIMEOUT 40)
endif()

ament_package()
