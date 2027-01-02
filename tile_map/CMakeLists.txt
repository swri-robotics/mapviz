cmake_minimum_required(VERSION 3.14.4)

project(tile_map)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

function(tile_map_ensure_interface_alias alias_target dependency_target)
  if(TARGET ${alias_target})
    return()
  endif()

  add_library(${alias_target} INTERFACE IMPORTED)
  set_target_properties(${alias_target} PROPERTIES
    INTERFACE_LINK_LIBRARIES ${dependency_target})
endfunction()

# ROS packages
find_package(ament_cmake REQUIRED)
find_package(mapviz REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(swri_math_util REQUIRED)
find_package(swri_transform_util REQUIRED)
find_package(tf2 REQUIRED)

# Link against the same Qt major version as rqt, rather than whichever Qt
# happens to be installed, so mapviz and its plugins never mix Qt5 and Qt6 when
# both are present. qt_gui_cpp reports the version it was built with through
# qt_gui_cpp_USE_QT_MAJOR_VERSION (Humble through Lyrical). Rolling dropped that
# variable along with Qt5 support, so fall back to the rqt_gui_cpp version,
# which switched to Qt6 in 1.10.3.
find_package(rqt_gui_cpp REQUIRED)
if(qt_gui_cpp_USE_QT_MAJOR_VERSION)
  set(QT_VERSION_MAJOR ${qt_gui_cpp_USE_QT_MAJOR_VERSION})
elseif(rqt_gui_cpp_VERSION VERSION_LESS "1.10.3")
  set(QT_VERSION_MAJOR 5)
else()
  set(QT_VERSION_MAJOR 6)
endif()
if(QT_VERSION_MAJOR EQUAL 5)
  find_package(Qt5 REQUIRED
    COMPONENTS
      Core
      Gui
      Network
      OpenGL
      Widgets
  )
else()
  find_package(Qt6 REQUIRED
    COMPONENTS
      Core
      Gui
      Network
      OpenGL
      OpenGLWidgets
      Widgets
  )
endif()

find_package(jsoncpp QUIET CONFIG)
if(NOT TARGET jsoncpp_lib)
  if(TARGET JsonCpp::JsonCpp)
    tile_map_ensure_interface_alias(jsoncpp_lib JsonCpp::JsonCpp)
  else()
    find_package(PkgConfig REQUIRED)
    pkg_check_modules(JSONCPP REQUIRED IMPORTED_TARGET jsoncpp)
    tile_map_ensure_interface_alias(jsoncpp_lib PkgConfig::JSONCPP)
  endif()
endif()

find_package(yaml-cpp QUIET CONFIG)
if(NOT TARGET yaml-cpp)
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(YamlCpp REQUIRED IMPORTED_TARGET yaml-cpp)
  tile_map_ensure_interface_alias(yaml-cpp PkgConfig::YamlCpp)
endif()

# Need to include the current dir to include the results of building Qt UI files
set(CMAKE_INCLUDE_CURRENT_DIR ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTOUIC_SEARCH_PATHS ${CMAKE_CURRENT_SOURCE_DIR}/src)

set(TILE_SRC_FILES
  src/cache_directory.cpp
  src/degrees_frame.cpp
  src/hide_keys.cpp
  src/image_cache.cpp
  src/texture_cache.cpp
  src/bing_source.cpp
  src/carto_source.cpp
  src/stadia_source.cpp
  src/tile_source.cpp
  src/wmts_source.cpp
  src/terrain.cpp
  src/buildings.cpp
  src/building_layer.cpp
  src/trees.cpp
  src/tree_layer.cpp
  src/scene_25d.cpp
  src/map_25d.cpp
  src/contours.cpp
  src/contour_layer.cpp
  src/elevation_set.cpp
  src/local_terrain_view.cpp
  src/${PROJECT_NAME}_view.cpp
)
set(QT_HEADERS
  include/${PROJECT_NAME}/image_cache.hpp
  include/${PROJECT_NAME}/tile_source.hpp
  include/${PROJECT_NAME}/wmts_source.hpp
  include/${PROJECT_NAME}/bing_source.hpp
  include/${PROJECT_NAME}/carto_source.hpp
  include/${PROJECT_NAME}/stadia_source.hpp
  include/${PROJECT_NAME}/building_layer.hpp
)

set(TILE_MAP_QT_LIBRARIES
  Qt${QT_VERSION_MAJOR}::Network
  Qt${QT_VERSION_MAJOR}::Core
  Qt${QT_VERSION_MAJOR}::Gui
  Qt${QT_VERSION_MAJOR}::OpenGL
  Qt${QT_VERSION_MAJOR}::Widgets
)

if(QT_VERSION_MAJOR EQUAL 6)
  list(APPEND TILE_MAP_QT_LIBRARIES Qt${QT_VERSION_MAJOR}::OpenGLWidgets)
endif()
set(TILE_MAP_QT_EXPORT_DEPENDENCIES
  Qt${QT_VERSION_MAJOR}Network
  Qt${QT_VERSION_MAJOR}Core
  Qt${QT_VERSION_MAJOR}Gui
  Qt${QT_VERSION_MAJOR}OpenGL
  Qt${QT_VERSION_MAJOR}Widgets)

if(QT_VERSION_MAJOR EQUAL 6)
  list(APPEND TILE_MAP_QT_EXPORT_DEPENDENCIES Qt${QT_VERSION_MAJOR}OpenGLWidgets)
endif()

add_library(${PROJECT_NAME} SHARED ${TILE_SRC_FILES} ${QT_HEADERS})
set_target_properties(${PROJECT_NAME} PROPERTIES
  AUTOMOC ON
  AUTOUIC ON
  AUTOUIC_SEARCH_PATHS "${CMAKE_CURRENT_SOURCE_DIR}/src"
  QT_MAJOR_VERSION ${QT_VERSION_MAJOR})
target_include_directories(${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

target_link_libraries(${PROJECT_NAME} PUBLIC
  ${TILE_MAP_QT_LIBRARIES}
  ${mapviz_TARGETS}
  rclcpp::rclcpp
  ${swri_transform_util_TARGETS}
  tf2::tf2)
target_link_libraries(${PROJECT_NAME} PRIVATE
  jsoncpp_lib
  yaml-cpp
  ${swri_math_util_TARGETS})

# swri_transform_util 3.10.0 added Transform::operator==, which TileMapView
# uses to skip reprojecting tiles when the transform has not changed.
if(swri_transform_util_VERSION VERSION_GREATER_EQUAL "3.10.0")
  target_compile_definitions(${PROJECT_NAME} PRIVATE TILE_MAP_HAVE_TRANSFORM_EQUALITY)
endif()

set(PLUGIN_SRC_FILES
  src/${PROJECT_NAME}_plugin.cpp)
set(PLUGIN_UI_FILES
  src/${PROJECT_NAME}_config.ui)

list(APPEND PLUGIN_SRC_FILES ${PLUGIN_UI_FILES} include/${PROJECT_NAME}/${PROJECT_NAME}_plugin.hpp)

add_library(${PROJECT_NAME}_plugin SHARED ${PLUGIN_SRC_FILES})
set_target_properties(${PROJECT_NAME}_plugin PROPERTIES
  AUTOMOC ON
  AUTOUIC ON
  AUTOUIC_SEARCH_PATHS "${CMAKE_CURRENT_SOURCE_DIR}/src"
  QT_MAJOR_VERSION ${QT_VERSION_MAJOR})
target_link_libraries(${PROJECT_NAME}_plugin PUBLIC
  ${PROJECT_NAME}
  ${mapviz_TARGETS})
target_link_libraries(${PROJECT_NAME}_plugin PRIVATE
  pluginlib::pluginlib
  yaml-cpp)

install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.hpp"
)

install(TARGETS ${PROJECT_NAME} ${PROJECT_NAME}_plugin
  EXPORT export_${PROJECT_NAME}
  RUNTIME DESTINATION bin
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
)

pluginlib_export_plugin_description_file(mapviz mapviz_plugins.xml)

# ros2 run tile_map make_elevation_set: builds elevation sets for offline use.
install(PROGRAMS scripts/make_elevation_set.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME make_elevation_set)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_${PROJECT_NAME}_view test/test_${PROJECT_NAME}_view.cpp)
  if(TARGET test_${PROJECT_NAME}_view)
    # ament_add_gtest() already used the plain signature on this target.
    target_link_libraries(test_${PROJECT_NAME}_view ${PROJECT_NAME})
  endif()

  ament_add_gtest(test_${PROJECT_NAME}_cache_directory test/test_cache_directory.cpp)
  if(TARGET test_${PROJECT_NAME}_cache_directory)
    target_link_libraries(test_${PROJECT_NAME}_cache_directory ${PROJECT_NAME})
  endif()

  ament_add_gtest(test_${PROJECT_NAME}_degrees_frame test/test_degrees_frame.cpp)
  if(TARGET test_${PROJECT_NAME}_degrees_frame)
    target_link_libraries(test_${PROJECT_NAME}_degrees_frame ${PROJECT_NAME})
  endif()

  ament_add_gtest(test_${PROJECT_NAME}_hide_keys test/test_hide_keys.cpp)
  if(TARGET test_${PROJECT_NAME}_hide_keys)
    target_link_libraries(test_${PROJECT_NAME}_hide_keys ${PROJECT_NAME})
  endif()

  ament_add_gtest(test_${PROJECT_NAME}_image_cache test/test_image_cache.cpp)
  if(TARGET test_${PROJECT_NAME}_image_cache)
    target_link_libraries(test_${PROJECT_NAME}_image_cache ${PROJECT_NAME})
  endif()

  ament_add_gtest(test_${PROJECT_NAME}_sources test/test_tile_sources.cpp)
  if(TARGET test_${PROJECT_NAME}_sources)
    target_link_libraries(test_${PROJECT_NAME}_sources ${PROJECT_NAME})
  endif()

  ament_add_gtest(test_${PROJECT_NAME}_terrain test/test_terrain.cpp)
  if(TARGET test_${PROJECT_NAME}_terrain)
    target_link_libraries(test_${PROJECT_NAME}_terrain ${PROJECT_NAME})
  endif()

  ament_add_gtest(test_${PROJECT_NAME}_buildings test/test_buildings.cpp)
  if(TARGET test_${PROJECT_NAME}_buildings)
    target_link_libraries(test_${PROJECT_NAME}_buildings ${PROJECT_NAME})
  endif()

  ament_add_gtest(test_${PROJECT_NAME}_contours test/test_contours.cpp)
  if(TARGET test_${PROJECT_NAME}_contours)
    target_link_libraries(test_${PROJECT_NAME}_contours ${PROJECT_NAME})
  endif()

  ament_add_gtest(test_${PROJECT_NAME}_elevation_set test/test_elevation_set.cpp)
  if(TARGET test_${PROJECT_NAME}_elevation_set)
    target_link_libraries(test_${PROJECT_NAME}_elevation_set ${PROJECT_NAME})
  endif()

  ament_add_gtest(test_${PROJECT_NAME}_reset_cache test/test_reset_cache.cpp)
  if(TARGET test_${PROJECT_NAME}_reset_cache)
    target_link_libraries(test_${PROJECT_NAME}_reset_cache ${PROJECT_NAME})
  endif()

  ament_add_gtest(test_${PROJECT_NAME}_trees test/test_trees.cpp)
  if(TARGET test_${PROJECT_NAME}_trees)
    target_link_libraries(test_${PROJECT_NAME}_trees ${PROJECT_NAME})
  endif()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_make_elevation_set test/test_make_elevation_set.py)

  # The plugin builds Qt widgets in its constructor, so the test needs a
  # platform plugin that works without a display.
  ament_add_gtest(test_${PROJECT_NAME}_plugin test/test_${PROJECT_NAME}_plugin.cpp
    ENV QT_QPA_PLATFORM=offscreen)
  if(TARGET test_${PROJECT_NAME}_plugin)
    target_link_libraries(test_${PROJECT_NAME}_plugin ${PROJECT_NAME}_plugin)
    # tile_map_plugin.hpp includes the plugin's AUTOUIC generated header.
    target_include_directories(test_${PROJECT_NAME}_plugin
      PRIVATE ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}_plugin_autogen/include)
  endif()

  ament_add_gtest(test_${PROJECT_NAME}_source_controls test/test_source_controls.cpp
    ENV QT_QPA_PLATFORM=offscreen)
  if(TARGET test_${PROJECT_NAME}_source_controls)
    target_link_libraries(test_${PROJECT_NAME}_source_controls ${PROJECT_NAME}_plugin)
    target_include_directories(test_${PROJECT_NAME}_source_controls
      PRIVATE ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}_plugin_autogen/include)
  endif()
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  mapviz
  rclcpp
  swri_transform_util
  tf2
  ${TILE_MAP_QT_EXPORT_DEPENDENCIES}
)
ament_package(CONFIG_EXTRAS cmake/tile_map-extras.cmake)
