cmake_minimum_required (VERSION 3.10 FATAL_ERROR)

project      (pcl-visualizer)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package (Qt5 REQUIRED COMPONENTS Widgets Core)
find_package (VTK REQUIRED COMPONENTS GUISupportQt)
find_package (PCL 1.10 REQUIRED COMPONENTS common io visualization filters features sample_consensus segmentation octree search kdtree)

if( NOT CMAKE_BUILD_TYPE )
  set( CMAKE_BUILD_TYPE Release CACHE STRING
       "Choosing Release build type - the fastest option."
       FORCE )
endif()

find_package(OpenMP)
if (OPENMP_FOUND)
    set (CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")
    set (CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
endif()

include_directories (${PCL_INCLUDE_DIRS})
link_directories    (${PCL_LIBRARY_DIRS})
add_definitions     (${PCL_DEFINITIONS})

include_directories ("${PROJECT_SOURCE_DIR}/include")

set  (project_SOURCES src/main.cpp src/thread_config.cpp src/pclviewer.cpp src/floordialog.cpp src/voxSAC.cpp src/regiongrowing.cpp src/preanalysis.cpp src/regions.cpp src/segmentPatch.cpp src/splitmerge.cpp src/recognition.cpp src/planeshape.cpp src/Stairs.cpp src/StairVector.cpp)
set  (project_HEADERS include/stairs/pclviewer.h include/stairs/floordialog.h)
set  (project_FORMS   src/pclviewer.ui)

QT5_WRAP_CPP (project_HEADERS_MOC   ${project_HEADERS})
QT5_WRAP_UI  (project_FORMS_HEADERS ${project_FORMS})

ADD_DEFINITIONS (${Qt5Widgets_DEFINITIONS} ${Qt5Core_DEFINITIONS})

ADD_EXECUTABLE  (pcl_visualizer ${project_SOURCES}
                                ${project_FORMS_HEADERS}
                                ${project_HEADERS_MOC})

TARGET_LINK_LIBRARIES (pcl_visualizer ${PCL_LIBRARIES} ${VTK_LIBRARIES} Qt5::Widgets Qt5::Core)
