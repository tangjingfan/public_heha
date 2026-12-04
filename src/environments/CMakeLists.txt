cmake_minimum_required(VERSION 3.8)
project(heha_environments)

find_package(ament_cmake REQUIRED)

# The building is generated into meshes/, which is linked instead of copied
install(CODE "
  file(MAKE_DIRECTORY \"${CMAKE_CURRENT_SOURCE_DIR}/meshes\")
  file(MAKE_DIRECTORY \"${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}\")
  file(CREATE_LINK \"${CMAKE_CURRENT_SOURCE_DIR}/meshes\"
    \"${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/meshes\" SYMBOLIC)
  execute_process(COMMAND python3 \"${CMAKE_CURRENT_SOURCE_DIR}/generate_building.py\"
    COMMAND_ERROR_IS_FATAL ANY)
")

ament_package()
