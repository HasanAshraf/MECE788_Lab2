cmake_minimum_required(VERSION 3.8)
project(gp180_description)
find_package(ament_cmake REQUIRED)

# Nothing to compile: install the model, meshes, configs and launch files
install(DIRECTORY urdf meshes config
        DESTINATION share/${PROJECT_NAME})

ament_package()
