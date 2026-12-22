cmake_minimum_required(VERSION 3.16)
# the arm's kinematics + the ESP-NOW protocol, shared with the dog firmware
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../common")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(pupperarm_arm)
