cmake_minimum_required(VERSION 3.8)
project(rt_planning)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# scripts/ ayni zamanda ice aktarilabilir bir Python paketidir (route_planner_node.py'nin
# rclpy'siz route_graph.py cekirdegini import edebilmesi icin, rt_decision/CMakeLists.txt ile
# ayni kalip) - hala saf ament_cmake, sadece scripts/'i site-packages'e de kuruyor.
ament_python_install_package(${PROJECT_NAME} PACKAGE_DIR scripts)

install(PROGRAMS
  scripts/obstacle_avoider_node.py
  scripts/manual_nav_goal.py
  scripts/route_planner_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# --- mppi_lane_critic: MPPI icin ozel serit-takip kritigi (NAV2_AUTONOMY_PLAN Feature 4) ---
# Python dugumlerinden ayri - bu bir pluginlib C++ hedefi, farkli bir derleme yolu.
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_mppi_controller REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(xtensor REQUIRED)
find_package(rt_msgs REQUIRED)

add_library(mppi_lane_critic SHARED
  plugins/mppi_lane_critic/src/mppi_lane_critic.cpp
)
# KRITIK: nav2_mppi_controller'in KENDI derleme bayraklariyla birebir ayni olmali.
# nav2'nin binari XTENSOR_USE_XSIMD + AVX2 ile derlenir ama bunlari CMake uzerinden
# DISARIYA AKTARMAZ. Bayraklar eslesmezse xt::xtensor'un bellek ayiricisi iki tarafta
# farkli tipe donusur (std::allocator 16-bayt vs xsimd hizali 32-bayt); kritigin
# `data.costs += cost` satiri optimizer'in maliyet tamponunu 16-bayt hizali bir
# tamponla degistirir ve nav2'nin hizali SIMD okumasi (vmovaps) controller_server'i
# SIGSEGV ile cokertir (2026-07-08'de canli olarak yasandi ve core dump ile dogrulandi).
# Asagidaki blok navigation2/jazzy/nav2_mppi_controller/CMakeLists.txt'nin aynasidir;
# check_cxx_compiler_flag kosullari sayesinde ayni CMakeLists Jetson'da (aarch64,
# AVX yok, NEON var) da nav2'nin oradaki binarisiyle uyumlu kalir.
target_compile_definitions(mppi_lane_critic PRIVATE XTENSOR_ENABLE_XSIMD XTENSOR_USE_XSIMD)
target_compile_options(mppi_lane_critic PRIVATE
  -O3 -finline-limit=10000000 -ffp-contract=fast -ffast-math -mtune=generic
)
include(CheckCXXCompilerFlag)
check_cxx_compiler_flag("-mno-avx512f" COMPILER_SUPPORTS_AVX512)
check_cxx_compiler_flag("-msse4.2" COMPILER_SUPPORTS_SSE4)
check_cxx_compiler_flag("-mavx2" COMPILER_SUPPORTS_AVX2)
check_cxx_compiler_flag("-mfma" COMPILER_SUPPORTS_FMA)
if(COMPILER_SUPPORTS_AVX512)
  target_compile_options(mppi_lane_critic PRIVATE -mno-avx512f)
endif()
if(COMPILER_SUPPORTS_SSE4)
  target_compile_options(mppi_lane_critic PRIVATE -msse4.2)
endif()
if(COMPILER_SUPPORTS_AVX2)
  target_compile_options(mppi_lane_critic PRIVATE -mavx2)
endif()
if(COMPILER_SUPPORTS_FMA)
  target_compile_options(mppi_lane_critic PRIVATE -mfma)
endif()
target_include_directories(mppi_lane_critic PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/plugins/mppi_lane_critic/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(mppi_lane_critic
  nav2_core
  nav2_costmap_2d
  nav2_mppi_controller
  pluginlib
  rclcpp
  rclcpp_lifecycle
  tf2
  tf2_geometry_msgs
  xtensor
  rt_msgs
)
pluginlib_export_plugin_description_file(nav2_mppi_controller plugins/mppi_lane_critic/mppi_lane_critic_plugin.xml)

install(
  TARGETS mppi_lane_critic
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)
install(
  DIRECTORY plugins/mppi_lane_critic/include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_route_graph test/test_route_graph.py)
  ament_add_pytest_test(test_route_planner_direct test/test_route_planner_direct.py)
  ament_add_pytest_test(test_route_planner_blockage test/test_route_planner_blockage.py)

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_mppi_lane_model test/test_mppi_lane_model.cpp)
  target_include_directories(test_mppi_lane_model PRIVATE
    plugins/mppi_lane_critic/include
  )
  ament_target_dependencies(test_mppi_lane_model xtensor)
endif()

ament_package()
