cmake_minimum_required(VERSION 3.16)

# Use the component from this repository checkout.
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../..")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(bno08x_wake_on_motion)
