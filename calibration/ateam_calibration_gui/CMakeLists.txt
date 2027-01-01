cmake_minimum_required(VERSION 3.8)
project(ateam_calibration_gui)

find_package(ament_cmake REQUIRED)

# Lichtblick extensions, built with npm in the build tree and installed
# unpacked, as Lichtblick keeps them in <home>/.lichtblick-suite/extensions.
set(EXT_NAME wheel_tuning)
set(EXT_SRC ${CMAKE_CURRENT_SOURCE_DIR}/extensions/${EXT_NAME})
set(EXT_BUILD ${CMAKE_CURRENT_BINARY_DIR}/extensions/${EXT_NAME})
file(GLOB EXT_SOURCES CONFIGURE_DEPENDS ${EXT_SRC}/src/*)
set(EXT_FILES package.json package-lock.json tsconfig.json README.md CHANGELOG.md)
list(TRANSFORM EXT_FILES PREPEND ${EXT_SRC}/ OUTPUT_VARIABLE EXT_FILE_PATHS)
file(MAKE_DIRECTORY ${EXT_BUILD})

add_custom_command(
  OUTPUT ${EXT_BUILD}/dist/extension.js
  COMMAND ${CMAKE_COMMAND} -E copy_directory ${EXT_SRC}/src ${EXT_BUILD}/src
  COMMAND ${CMAKE_COMMAND} -E copy ${EXT_FILE_PATHS} ${EXT_BUILD}
  COMMAND npm ci --no-audit --no-fund --loglevel=error
  COMMAND npm run --silent lichtblick:prepublish
  WORKING_DIRECTORY ${EXT_BUILD}
  DEPENDS ${EXT_SOURCES} ${EXT_FILE_PATHS}
  COMMENT "Building the ${EXT_NAME} Lichtblick extension"
)
add_custom_target(${EXT_NAME}_extension ALL DEPENDS ${EXT_BUILD}/dist/extension.js)

install(
  FILES ${EXT_BUILD}/package.json ${EXT_BUILD}/README.md ${EXT_BUILD}/CHANGELOG.md
  DESTINATION share/${PROJECT_NAME}/extensions/${EXT_NAME}
)
install(
  DIRECTORY ${EXT_BUILD}/dist
  DESTINATION share/${PROJECT_NAME}/extensions/${EXT_NAME}
)
install(DIRECTORY launch layouts DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  # the extension is an npm project; a local node_modules holds third party files
  file(GLOB_RECURSE AMENT_LINT_AUTO_FILE_EXCLUDE ${EXT_SRC}/*)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
