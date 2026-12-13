# Copyright (c) 2026, Southwest Research Institute® (SwRI®)
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#     * Redistributions of source code must retain the above copyright
#       notice, this list of conditions and the following disclaimer.
#     * Redistributions in binary form must reproduce the above copyright
#       notice, this list of conditions and the following disclaimer in the
#       documentation and/or other materials provided with the distribution.
#     * Neither the name of the Southwest Research Institute® (SwRI®) nor the
#       names of its contributors may be used to endorse or promote products
#       derived from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY
# DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
# (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
# ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
# (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
# SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

# Configures a downstream project that includes EXTRAS_FILE, against an OpenCV
# that has only the core module and with pkg-config finding nothing.  Run with
#   cmake -DEXTRAS_FILE=<file> -DWORK_DIR=<dir> -P test_extras_opencv_core.cmake

file(REMOVE_RECURSE "${WORK_DIR}")

file(WRITE "${WORK_DIR}/opencv/OpenCVConfig.cmake" [=[
set(OpenCV_FOUND TRUE)
foreach(component IN LISTS OpenCV_FIND_COMPONENTS)
  if(NOT component STREQUAL "core")
    set(OpenCV_FOUND FALSE)
    set(OpenCV_NOT_FOUND_MESSAGE "This OpenCV has no ${component} module")
  endif()
endforeach()
if(OpenCV_FOUND AND NOT TARGET opencv_core)
  add_library(opencv_core INTERFACE IMPORTED)
endif()
]=])

file(WRITE "${WORK_DIR}/source/CMakeLists.txt" [=[
cmake_minimum_required(VERSION 3.16)
project(extras_downstream NONE)
# Only OpenCV is under test here.
add_library(yaml-cpp INTERFACE IMPORTED)
include("${EXTRAS_FILE}")
if(NOT TARGET opencv_core)
  message(FATAL_ERROR "${EXTRAS_FILE} did not provide opencv_core")
endif()
]=])

set(ENV{PKG_CONFIG_LIBDIR} "${WORK_DIR}/no_pkg_config")
set(ENV{PKG_CONFIG_PATH} "")
execute_process(
  COMMAND "${CMAKE_COMMAND}"
    -S "${WORK_DIR}/source"
    -B "${WORK_DIR}/build"
    "-DEXTRAS_FILE=${EXTRAS_FILE}"
    "-DOpenCV_DIR=${WORK_DIR}/opencv"
  RESULT_VARIABLE result)
if(NOT result EQUAL 0)
  message(FATAL_ERROR
    "A package using ${EXTRAS_FILE} failed to configure with only OpenCV core")
endif()
