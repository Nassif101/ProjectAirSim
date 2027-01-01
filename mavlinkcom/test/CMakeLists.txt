cmake_minimum_required(VERSION 3.5.0)
project(MavLinkTest)

include_directories(
  ../include
  ../common_utils
)

set(PROJECT_CPP ${PROJECT_NAME}_sources)
file(GLOB_RECURSE PROJECT_CPP "./*.cpp")
add_executable(${PROJECT_NAME} EXCLUDE_FROM_ALL ${PROJECT_CPP})


target_include_directories(
    ${PROJECT_NAME}
    PRIVATE
        ${JSON_INCLUDE_DIR}
)

target_link_libraries(${PROJECT_NAME} mavlinkcom)
