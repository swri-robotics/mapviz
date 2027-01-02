cmake_minimum_required(VERSION 3.14.4)

project(multires_image)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(MULTIRES_WIDGET_AUTOGEN_INCLUDE_DIR
  ${CMAKE_CURRENT_BINARY_DIR}/multires_widget_autogen/include)
set(MULTIRES_PLUGIN_AUTOGEN_INCLUDE_DIR
  ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}_plugin_autogen/include)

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
      OpenGL
      Widgets
  )
else()
  find_package(Qt6 REQUIRED
    COMPONENTS
      Core
      Gui
      OpenGL
      OpenGLWidgets
      Widgets
  )
endif()

set(CMAKE_INCLUDE_CURRENT_DIR ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTOUIC_SEARCH_PATHS ${CMAKE_CURRENT_SOURCE_DIR}/src)

set(MULTIRES_IMAGE_QT_LIBRARIES
  Qt${QT_VERSION_MAJOR}::Core
  Qt${QT_VERSION_MAJOR}::Gui
  Qt${QT_VERSION_MAJOR}::OpenGL
  Qt${QT_VERSION_MAJOR}::Widgets
)

if(QT_VERSION_MAJOR EQUAL 6)
  list(APPEND MULTIRES_IMAGE_QT_LIBRARIES Qt${QT_VERSION_MAJOR}::OpenGLWidgets)
endif()
set(MULTIRES_IMAGE_QT_EXPORT_DEPENDENCIES
  Qt${QT_VERSION_MAJOR}Core
  Qt${QT_VERSION_MAJOR}Gui
  Qt${QT_VERSION_MAJOR}OpenGL
  Qt${QT_VERSION_MAJOR}Widgets)

if(QT_VERSION_MAJOR EQUAL 6)
  list(APPEND MULTIRES_IMAGE_QT_EXPORT_DEPENDENCIES Qt${QT_VERSION_MAJOR}OpenGLWidgets)
endif()

# Build libtile_cache
set(TILE_SRC_FILES
  src/tile.cpp
  src/tile_cache.cpp
  src/tile_set.cpp
  src/tile_set_layer.cpp
)
set(TILE_HEADER_FILES
  include/${PROJECT_NAME}/tile_cache.hpp
)

add_library(${PROJECT_NAME}
  ${TILE_SRC_FILES}
  ${TILE_HEADER_FILES})
set_target_properties(${PROJECT_NAME} PROPERTIES
  AUTOMOC ON
  AUTOUIC ON
  AUTOUIC_SEARCH_PATHS "${CMAKE_CURRENT_SOURCE_DIR}/src"
  QT_MAJOR_VERSION ${QT_VERSION_MAJOR})

target_include_directories(${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

target_link_libraries(${PROJECT_NAME} PUBLIC
  ${MULTIRES_IMAGE_QT_LIBRARIES}
  ${swri_transform_util_TARGETS}
  tf2::tf2
)
target_link_libraries(${PROJECT_NAME} PRIVATE
  ${mapviz_TARGETS}
  ${swri_math_util_TARGETS}
)
target_compile_definitions(${PROJECT_NAME} PRIVATE
  WFlags=WindowFlags
)

# Build libmultires_widget
set(UI_FILES
  src/QGLMap.ui
  src/multires_config.ui
)
set(WIDGET_SRC_FILES
  src/tile_view.cpp
  src/QGLMap.cpp
)
set(WIDGET_HEADER_FILES
  include/${PROJECT_NAME}/QGLMap.hpp
)

add_library(multires_widget
  ${WIDGET_SRC_FILES}
  ${WIDGET_HEADER_FILES}
  src/QGLMap.ui
)
set_target_properties(multires_widget PROPERTIES
  AUTOMOC ON
  AUTOUIC ON
  AUTOUIC_SEARCH_PATHS "${CMAKE_CURRENT_SOURCE_DIR}/src"
  QT_MAJOR_VERSION ${QT_VERSION_MAJOR})
target_include_directories(multires_widget
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${MULTIRES_WIDGET_AUTOGEN_INCLUDE_DIR}>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(multires_widget PUBLIC
  ${PROJECT_NAME}
  ${MULTIRES_IMAGE_QT_LIBRARIES}
)
target_link_libraries(multires_widget PRIVATE
  ${mapviz_TARGETS}
)
target_compile_definitions(multires_widget PRIVATE
  WFlags=WindowFlags
)

# Build nodes
set(VIEW_NODE_SRC_FILES
  src/nodes/multires_view_main.cpp
  src/nodes/multires_view_node.cpp
)
set(VIEW_NODE_HEADER_FILES
  include/${PROJECT_NAME}/multires_view_node.hpp
)
add_executable(multires_view_node
  ${VIEW_NODE_SRC_FILES}
  ${VIEW_NODE_HEADER_FILES})
set_target_properties(multires_view_node PROPERTIES
  AUTOMOC ON
  AUTOUIC ON
  AUTOUIC_SEARCH_PATHS "${CMAKE_CURRENT_SOURCE_DIR}/src"
  QT_MAJOR_VERSION ${QT_VERSION_MAJOR})
target_link_libraries(multires_view_node PRIVATE
  multires_widget
  rclcpp::rclcpp
)
target_compile_definitions(multires_view_node PRIVATE
  WFlags=WindowFlags
)

# Build mapviz plugin
set(MAPVIZ_SRC_FILES
  src/${PROJECT_NAME}_plugin.cpp
  src/multires_view.cpp
)
set(MAPVIZ_HEADER_FILES
  include/${PROJECT_NAME}/${PROJECT_NAME}_plugin.hpp
)

add_library(${PROJECT_NAME}_plugin SHARED
  ${MAPVIZ_SRC_FILES}
  ${MAPVIZ_HEADER_FILES}
  src/multires_config.ui
)
set_target_properties(${PROJECT_NAME}_plugin PROPERTIES
  AUTOMOC ON
  AUTOUIC ON
  AUTOUIC_SEARCH_PATHS "${CMAKE_CURRENT_SOURCE_DIR}/src"
  QT_MAJOR_VERSION ${QT_VERSION_MAJOR})

target_include_directories(${PROJECT_NAME}_plugin
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${MULTIRES_PLUGIN_AUTOGEN_INCLUDE_DIR}>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

target_link_libraries(${PROJECT_NAME}_plugin PUBLIC
  ${PROJECT_NAME}
  multires_widget
  ${mapviz_TARGETS}
)
target_link_libraries(${PROJECT_NAME}_plugin PRIVATE
  pluginlib::pluginlib
  rclcpp::rclcpp
)
target_compile_definitions(${PROJECT_NAME}_plugin PRIVATE
  WFlags=WindowFlags
)

### Install ${PROJECT_NAME} plugin ###
install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.hpp"
)

install(FILES
  ${MULTIRES_WIDGET_AUTOGEN_INCLUDE_DIR}/ui_QGLMap.h
  ${MULTIRES_PLUGIN_AUTOGEN_INCLUDE_DIR}/ui_multires_config.h
  DESTINATION include/${PROJECT_NAME}
)

# Install executables/nodes
install(TARGETS multires_view_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install and export libraries
install(TARGETS ${PROJECT_NAME}
  multires_widget
  ${PROJECT_NAME}_plugin
  EXPORT export_${PROJECT_NAME}
  RUNTIME DESTINATION bin
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
)

install(PROGRAMS nodes/mapviz_tile_loader
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
  FILES_MATCHING
    PATTERN "*.launch.xml"
    PATTERN "*.launch.py"
    PATTERN "*.launch"
)

pluginlib_export_plugin_description_file(mapviz mapviz_plugins.xml)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_tile_set test/test_tile_set.cpp)
  if(TARGET test_tile_set)
    # ament_add_gtest() already used the plain signature on this target.
    target_link_libraries(test_tile_set ${PROJECT_NAME})
  endif()

  ament_add_gtest(test_tile test/test_tile.cpp)
  if(TARGET test_tile)
    target_link_libraries(test_tile ${PROJECT_NAME})
  endif()

  ament_add_gtest(test_tile_cache test/test_tile_cache.cpp)
  if(TARGET test_tile_cache)
    target_link_libraries(test_tile_cache ${PROJECT_NAME})
  endif()

  # It starts a display of its own if there's none, to draw with OpenGL.
  ament_add_gtest(test_tile_loading test/test_tile_loading.cpp
    TIMEOUT 180)
  if(TARGET test_tile_loading)
    target_link_libraries(test_tile_loading ${PROJECT_NAME}_plugin multires_widget)
  endif()

  ament_add_gtest(test_qglmap test/test_qglmap.cpp)
  if(TARGET test_qglmap)
    target_link_libraries(test_qglmap multires_widget)
  endif()

  ament_add_gtest(test_queued_signals test/test_queued_signals.cpp)
  if(TARGET test_queued_signals)
    target_link_libraries(test_queued_signals ${PROJECT_NAME} multires_widget)
  endif()

  ament_add_gtest(test_multires_image_plugin test/test_multires_image_plugin.cpp
    ENV QT_QPA_PLATFORM=offscreen)
  if(TARGET test_multires_image_plugin)
    target_link_libraries(test_multires_image_plugin ${PROJECT_NAME}_plugin)
  endif()

  # The window is part of the program, not of a library.
  ament_add_gtest(test_multires_view_node
    test/test_multires_view_node.cpp
    src/nodes/multires_view_node.cpp
    ${VIEW_NODE_HEADER_FILES}
    ENV QT_QPA_PLATFORM=offscreen)
  if(TARGET test_multires_view_node)
    set_target_properties(test_multires_view_node PROPERTIES
      AUTOMOC ON
      QT_MAJOR_VERSION ${QT_VERSION_MAJOR})
    target_link_libraries(test_multires_view_node multires_widget rclcpp::rclcpp)
  endif()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_mapviz_tile_loader test/test_mapviz_tile_loader.py)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  mapviz
  ${MULTIRES_IMAGE_QT_EXPORT_DEPENDENCIES}
  rclcpp
  swri_transform_util
  tf2
)
ament_package()
