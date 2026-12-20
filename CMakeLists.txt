cmake_minimum_required(VERSION 3.21)

project(MT_ObjSLAM
        VERSION 0.1.0
        DESCRIPTION "Dense object SLAM based on InfiniTAM"
        LANGUAGES CXX)

include(GNUInstallDirs)
include(CTest)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(MT_OBJSLAM_BUILD_GUI "Build the Pangolin-based TrackerMapper GUI" ON)
option(MT_OBJSLAM_BUILD_CLI "Build the headless TrackerMapper_CLI executable" ON)
option(MT_OBJSLAM_FETCH_PANGOLIN
       "Fetch Pangolin when its submodule is not initialized"
       OFF)
set(MT_OBJSLAM_PANGOLIN_GIT_TAG "c2a6ef524401945b493f14f8b5b8aa76cc7d71a9"
    CACHE STRING "Pangolin revision used by the fallback FetchContent build")

# These names are kept compatible with the legacy InfiniTAM CMake files.
option(WITH_CUDA "Build with CUDA support" OFF)
set(MT_OBJSLAM_CUDA_ARCHITECTURES "" CACHE STRING
    "CUDA compute capabilities to compile, separated by semicolons (for example 120)")
option(WITH_FFMPEG "Build with FFmpeg input support" OFF)
option(WITH_OPENMP "Build with OpenMP support" ON)
option(WITH_PNG "Build with libpng image support" ON)
option(WITH_GLUT "Build legacy GLUT sample applications" OFF)

find_package(Boost REQUIRED COMPONENTS filesystem system)
find_package(Threads REQUIRED)
find_package(OpenGL REQUIRED)

find_path(MT_OBJSLAM_EIGEN_INCLUDE_DIR
          NAMES eigen3/Eigen/Core
          DOC "Parent include directory containing eigen3/Eigen")
if(NOT MT_OBJSLAM_EIGEN_INCLUDE_DIR)
  message(FATAL_ERROR "Eigen headers were not found. Install libeigen3-dev or set MT_OBJSLAM_EIGEN_INCLUDE_DIR.")
endif()

find_path(MT_OBJSLAM_EIGEN3_INCLUDE_DIR
          NAMES Eigen/Core
          PATHS "${MT_OBJSLAM_EIGEN_INCLUDE_DIR}/eigen3"
                "${MT_OBJSLAM_EIGEN_INCLUDE_DIR}"
          DOC "Eigen include directory containing Eigen/Core")
if(NOT MT_OBJSLAM_EIGEN3_INCLUDE_DIR)
  message(FATAL_ERROR "Eigen/Core was not found below ${MT_OBJSLAM_EIGEN_INCLUDE_DIR}.")
endif()

if(WITH_OPENMP)
  find_package(OpenMP REQUIRED)
endif()

if(WITH_PNG)
  find_package(PNG REQUIRED)
endif()

if(WITH_CUDA)
  if(NOT MT_OBJSLAM_CUDA_ARCHITECTURES)
    message(FATAL_ERROR
            "Set MT_OBJSLAM_CUDA_ARCHITECTURES for a CUDA build (for example 120 for RTX 5090).")
  endif()
  set(CMAKE_CUDA_ARCHITECTURES "${MT_OBJSLAM_CUDA_ARCHITECTURES}" CACHE STRING
      "CUDA architectures to compile" FORCE)
  if(NOT CMAKE_CUDA_COMPILER)
    if(CUDAToolkit_ROOT AND EXISTS "${CUDAToolkit_ROOT}/bin/nvcc")
      set(CMAKE_CUDA_COMPILER "${CUDAToolkit_ROOT}/bin/nvcc")
    elseif(DEFINED ENV{CUDA_HOME} AND EXISTS "$ENV{CUDA_HOME}/bin/nvcc")
      set(CMAKE_CUDA_COMPILER "$ENV{CUDA_HOME}/bin/nvcc")
    elseif(EXISTS "/usr/local/cuda/bin/nvcc")
      set(CMAKE_CUDA_COMPILER "/usr/local/cuda/bin/nvcc")
    endif()
  endif()
  enable_language(CUDA)
  set(CMAKE_CUDA_STANDARD 17)
  set(CMAKE_CUDA_STANDARD_REQUIRED ON)
  find_package(CUDAToolkit REQUIRED)
endif()

# The original Pangolin fork is pinned as a submodule. FetchContent provides a
# clean-clone escape hatch for Docker and environments that do not initialize
# Git submodules.
if(MT_OBJSLAM_BUILD_GUI)
  set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
  set(BUILD_TESTS OFF CACHE BOOL "" FORCE)
  set(BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)
  set(BUILD_PANGOLIN_PYTHON OFF CACHE BOOL "" FORCE)
  set(BUILD_PANGOLIN_VIDEO OFF CACHE BOOL "" FORCE)
  set(BUILD_PANGOLIN_FFMPEG OFF CACHE BOOL "" FORCE)
  set(BUILD_PANGOLIN_OPENNI OFF CACHE BOOL "" FORCE)
  set(BUILD_PANGOLIN_OPENNI2 OFF CACHE BOOL "" FORCE)
  set(BUILD_PANGOLIN_LIBREALSENSE OFF CACHE BOOL "" FORCE)
  set(BUILD_PANGOLIN_LIBUVC OFF CACHE BOOL "" FORCE)
  set(BUILD_PANGOLIN_DEPTHSENSE OFF CACHE BOOL "" FORCE)
  set(BUILD_PANGOLIN_TELICAM OFF CACHE BOOL "" FORCE)
  set(BUILD_PANGOLIN_PLEORA OFF CACHE BOOL "" FORCE)

  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/External/Pangolin/CMakeLists.txt")
    set(MT_OBJSLAM_PANGOLIN_SOURCE_DIR
        "${CMAKE_CURRENT_SOURCE_DIR}/External/Pangolin")
    add_subdirectory(External/Pangolin EXCLUDE_FROM_ALL)
  elseif(MT_OBJSLAM_FETCH_PANGOLIN)
    include(FetchContent)
    FetchContent_Declare(
      pangolin
      GIT_REPOSITORY https://github.com/stevenlovegrove/Pangolin.git
      GIT_TAG        ${MT_OBJSLAM_PANGOLIN_GIT_TAG}
      GIT_SHALLOW    FALSE)
    FetchContent_MakeAvailable(pangolin)
    set(MT_OBJSLAM_PANGOLIN_SOURCE_DIR "${pangolin_SOURCE_DIR}")
  else()
    message(FATAL_ERROR
            "Pangolin is required for MT_OBJSLAM_BUILD_GUI. Initialize External/Pangolin or set MT_OBJSLAM_FETCH_PANGOLIN=ON.")
  endif()

  if(NOT TARGET pangolin)
    message(FATAL_ERROR "The Pangolin source did not create the expected 'pangolin' target.")
  endif()

  set(MT_OBJSLAM_PANGOLIN_INCLUDE_DIRS
      "${MT_OBJSLAM_PANGOLIN_SOURCE_DIR}/include"
      "${CMAKE_CURRENT_BINARY_DIR}/External/Pangolin/src/include"
      "${MT_OBJSLAM_EIGEN3_INCLUDE_DIR}")
endif()

# InfiniTAM is currently a vendored dependency. Its child CMake project still
# defines the libraries consumed by ObjSLAM, so keep it isolated from the
# default build while linking its libraries through normal target names.
set(WITH_CUDA ${WITH_CUDA} CACHE BOOL "InfiniTAM CUDA support" FORCE)
set(WITH_FFMPEG ${WITH_FFMPEG} CACHE BOOL "InfiniTAM FFmpeg support" FORCE)
set(WITH_OPENMP ${WITH_OPENMP} CACHE BOOL "InfiniTAM OpenMP support" FORCE)
set(WITH_PNG ${WITH_PNG} CACHE BOOL "InfiniTAM PNG support" FORCE)
set(WITH_GLUT ${WITH_GLUT} CACHE BOOL "InfiniTAM GLUT support" FORCE)
set(INFINITAM_BUILD_APPS OFF CACHE BOOL "Do not build InfiniTAM sample applications" FORCE)
add_subdirectory(External/InfiniTAM/InfiniTAM EXCLUDE_FROM_ALL)

# The thesis-era InfiniTAM headers include ObjSLAM types by repository-root
# paths. Keep this compatibility path scoped to the affected legacy target.
if(TARGET ITMLib)
  target_include_directories(ITMLib PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
endif()

set(MT_OBJSLAM_COMMON_SOURCES
    src/ObjSLAM/DatasetReader.cpp
    src/ObjSLAM/DatasetReader.h
    src/ObjSLAM/LPD_RAW_Pose.cpp
    src/ObjSLAM/LPD_RAW_Pose.h
    src/ObjSLAM/ObjCameraPose.cpp
    src/ObjSLAM/ObjCameraPose.h
    src/ObjSLAM/ObjSLAMCamera.cpp
    src/ObjSLAM/ObjSLAMCamera.h
    src/ObjSLAM/ObjSLAMDataTypes.h
    src/ObjSLAM/ObjSLAMMainEngine.cpp
    src/ObjSLAM/ObjSLAMMainEngine.h
    src/ObjSLAM/ObjSLAMMappingEngine.h
    src/ObjSLAM/ObjSLAMMappingEngine.tpp
    src/ObjSLAM/ObjSLAMTrackingEngine.cpp
    src/ObjSLAM/ObjSLAMTrackingEngine.h
    src/ObjSLAM/ObjSLAMVoxelSceneParams.h
    src/ObjSLAM/ObjectClassLabel_Group.h
    src/ObjSLAM/ObjectClassLabel_Group.tpp
    src/ObjSLAM/ObjectInstance.h
    src/ObjSLAM/ObjectInstance.tpp
    src/ObjSLAM/ObjectInstanceScene.h
    src/ObjSLAM/ObjectInstanceScene.tpp
    src/ObjSLAM/ObjectView.h
    src/ObjSLAM/ObjectView.tpp
    src/ObjSLAM/LPD_Dataset_Reader.h
    src/ObjSLAM/TeddyReader.cpp
    src/ObjSLAM/TeddyReader.h
    src/ObjSLAM/TUM_Reader.cpp
    src/ObjSLAM/TUM_Reader.h)

set(MT_OBJSLAM_INCLUDE_DIRS
    "${CMAKE_CURRENT_SOURCE_DIR}"
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/ObjSLAM"
    "${CMAKE_CURRENT_SOURCE_DIR}/External"
    "${CMAKE_CURRENT_SOURCE_DIR}/External/InfiniTAM"
    "${CMAKE_CURRENT_SOURCE_DIR}/External/InfiniTAM/InfiniTAM"
    "${MT_OBJSLAM_EIGEN_INCLUDE_DIR}"
    "${MT_OBJSLAM_EIGEN3_INCLUDE_DIR}")

set(MT_OBJSLAM_BOOST_LIBRARIES)
if(TARGET Boost::filesystem AND TARGET Boost::system)
  list(APPEND MT_OBJSLAM_BOOST_LIBRARIES Boost::filesystem Boost::system)
else()
  list(APPEND MT_OBJSLAM_BOOST_LIBRARIES ${Boost_LIBRARIES})
endif()

add_library(mt_objslam_core STATIC ${MT_OBJSLAM_COMMON_SOURCES})
add_library(MT_ObjSLAM::core ALIAS mt_objslam_core)
target_include_directories(mt_objslam_core PUBLIC ${MT_OBJSLAM_INCLUDE_DIRS})
target_compile_features(mt_objslam_core PUBLIC cxx_std_14)
target_link_libraries(mt_objslam_core
                      PUBLIC
                        ${MT_OBJSLAM_BOOST_LIBRARIES}
                        Threads::Threads
                        InputSource
                        ITMLib
                        MiniSlamGraphLib
                        ORUtils
                        FernRelocLib)

if(WITH_OPENMP)
  target_link_libraries(mt_objslam_core PUBLIC OpenMP::OpenMP_CXX)
endif()

if(WITH_PNG)
  target_link_libraries(mt_objslam_core PUBLIC PNG::PNG)
endif()

if(NOT WITH_CUDA)
  target_compile_definitions(mt_objslam_core PUBLIC COMPILE_WITHOUT_CUDA)
endif()

if(WITH_OPENMP)
  target_compile_definitions(mt_objslam_core PUBLIC WITH_OPENMP)
endif()

if(CUDAToolkit_FOUND AND TARGET CUDA::cudart)
  target_link_libraries(mt_objslam_core PUBLIC CUDA::cudart)
endif()

set_target_properties(mt_objslam_core PROPERTIES
                      ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")

if(MT_OBJSLAM_BUILD_CLI)
  add_executable(TrackerMapper_CLI
                 src/ObjSLAM/ObjSLAM_TrackerMapper_CLI.cpp)
  target_link_libraries(TrackerMapper_CLI PRIVATE mt_objslam_core)
  set_target_properties(TrackerMapper_CLI PROPERTIES
                        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
  install(TARGETS TrackerMapper_CLI RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endif()

if(MT_OBJSLAM_BUILD_GUI)
  add_executable(TrackerMapper
                 src/ObjSLAM/ObjSLAM_TrackerMapper_Test.cpp
                 src/ObjSLAM/ObjSLAMUI.cpp
                 src/ObjSLAM/ObjSLAMUI.h)
  target_include_directories(TrackerMapper PRIVATE ${MT_OBJSLAM_PANGOLIN_INCLUDE_DIRS})
  target_link_libraries(TrackerMapper PRIVATE mt_objslam_core pangolin)
  if(TARGET OpenGL::GL)
    target_link_libraries(TrackerMapper PRIVATE OpenGL::GL)
  else()
    target_link_libraries(TrackerMapper PRIVATE ${OPENGL_LIBRARIES})
  endif()
  set_target_properties(TrackerMapper PROPERTIES
                        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
  install(TARGETS TrackerMapper RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endif()

install(TARGETS mt_objslam_core
        ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR})

message(STATUS "MT_ObjSLAM configuration")
message(STATUS "  GUI:     ${MT_OBJSLAM_BUILD_GUI}")
message(STATUS "  CLI:     ${MT_OBJSLAM_BUILD_CLI}")
message(STATUS "  CUDA:    ${WITH_CUDA}")
message(STATUS "  OpenMP:  ${WITH_OPENMP}")
message(STATUS "  PNG:     ${WITH_PNG}")
message(STATUS "  FFmpeg:  ${WITH_FFMPEG}")
