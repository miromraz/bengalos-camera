cmake_minimum_required(VERSION 3.16)
project(sunfish-portrait CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
enable_testing()
add_executable(unit test_unit.cpp)
find_package(OpenMP REQUIRED)
target_link_libraries(unit OpenMP::OpenMP_CXX)
target_compile_options(unit PRIVATE -Wall -Wextra -Werror)
add_test(NAME unit COMMAND unit)

# ncnn and libjpeg-turbo are external dependencies
find_package(ncnn REQUIRED)
find_package(libjpeg-turbo REQUIRED)
add_executable(sunfish-portrait main.cpp faces.cpp portrait.cpp)
target_link_libraries(sunfish-portrait ncnn libjpeg-turbo::jpeg-static OpenMP::OpenMP_CXX)
target_compile_options(sunfish-portrait PRIVATE -Wall -Wextra -Werror)
# sunfish-faces is the same file under another name
add_custom_command(TARGET sunfish-portrait POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E create_symlink sunfish-portrait sunfish-faces)
