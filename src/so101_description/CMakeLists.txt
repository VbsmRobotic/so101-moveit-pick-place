cmake_minimum_required(VERSION 3.8)
# Author: Vahid Behtaji <vahidbehtaji2013@gmail.com>
project(so101_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf config launch rviz
  DESTINATION share/${PROJECT_NAME}
  PATTERN "export" EXCLUDE
)

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/urdf/export")
  install(DIRECTORY urdf/export/
    DESTINATION share/${PROJECT_NAME}/urdf/export
  )
endif()

install(DIRECTORY meshes
  DESTINATION share/${PROJECT_NAME}
)

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/urdf/vendor")
  install(DIRECTORY urdf/vendor/
    DESTINATION share/${PROJECT_NAME}/urdf/vendor
  )
endif()

ament_package()
