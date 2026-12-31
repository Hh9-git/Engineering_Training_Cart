cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

# VQF 官方实现是 C++（User_File/Middleware/Algorithm/VQF）
set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME ET_Cart)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}
    User_File/Middleware/Algorithm/alg_pid.c
    User_File/Middleware/Algorithm/alg_pid.h
    User_File/Vision/QR.c
    User_File/Vision/QR.h
    User_File/Vision/visual_instruction.h)

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Collect all user source files (re-globbed automatically at build time)
file(GLOB_RECURSE USER_SOURCES CONFIGURE_DEPENDS
    ${CMAKE_SOURCE_DIR}/User_File/*.c
    ${CMAKE_SOURCE_DIR}/User_File/*.cpp)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${USER_SOURCES}
)

# Collect all user include directories
file(GLOB_RECURSE USER_HEADERS CONFIGURE_DEPENDS
    ${CMAKE_SOURCE_DIR}/User_File/*.h
    ${CMAKE_SOURCE_DIR}/User_File/*.hpp)
foreach(HEADER ${USER_HEADERS})
    get_filename_component(DIR ${HEADER} DIRECTORY)
    list(APPEND USER_INCLUDE_DIRS ${DIR})
endforeach()
list(REMOVE_DUPLICATES USER_INCLUDE_DIRS)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${USER_INCLUDE_DIRS}
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # VQF 全 float 运算（vqf.cpp 与 alg_vqf.cpp 必须看到同一个 typedef）
    VQF_SINGLE_PRECISION
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
