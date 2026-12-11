cmake_minimum_required(VERSION 3.16)
project(merge_pcd LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(PCL 1.12 REQUIRED COMPONENTS common io)
add_definitions(${PCL_DEFINITIONS})

add_library(pcd_merge STATIC src/pcd_merge.cpp)
target_include_directories(pcd_merge PUBLIC src ${PCL_INCLUDE_DIRS})
target_link_libraries(pcd_merge PUBLIC ${PCL_LIBRARIES})

add_executable(merge_pcd src/main.cpp)
target_link_libraries(merge_pcd PRIVATE pcd_merge)

add_executable(pcd_merge_tests tests/test_pcd_merge.cpp)
target_link_libraries(pcd_merge_tests PRIVATE pcd_merge)

enable_testing()
add_test(NAME pcd_merge_tests COMMAND pcd_merge_tests $<TARGET_FILE:merge_pcd>)
