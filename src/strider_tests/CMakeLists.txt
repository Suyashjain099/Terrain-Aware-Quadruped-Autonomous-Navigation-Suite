cmake_minimum_required(VERSION 3.16)
project(strider_tests)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/climb_platform_demo.py
  scripts/generate_report.py
  scripts/run_acceptance.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_lint_auto REQUIRED)

  ament_add_pytest_test(test_report_generator test/test_report_generator.py)

  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
