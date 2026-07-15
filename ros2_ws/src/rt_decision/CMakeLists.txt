cmake_minimum_required(VERSION 3.8)
project(rt_decision)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# scripts/ ayni zamanda ice aktarilabilir bir Python paketidir (decision_node.py'nin
# decision_context.py ve states/ altindaki durum siniflarini import edebilmesi icin);
# bu repo'da setup.py/ament_python kullanilmadigindan ament_cmake_python bilesenini
# kullaniyoruz - hala saf ament_cmake, sadece scripts/'i site-packages'e de kuruyor.
ament_python_install_package(${PROJECT_NAME} PACKAGE_DIR scripts)

install(PROGRAMS
  scripts/decision_node.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
  # CMake bu çalışma alanındaki pytest'siz .venv'i önbelleğe alabilir; ROS hedeflerinde sistem
  # Python'u kullanıldığı için test de aynı yorumlayıcıyla koşturulur.
  ament_add_pytest_test(
    test_state_navigating test/test_state_navigating.py
    PYTHON_EXECUTABLE /usr/bin/python3
  )
endif()

ament_package()
