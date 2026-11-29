cmake_minimum_required(VERSION 3.16)
project(task_1 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

# 只声明真正用到的模块，避免把无关的 OpenCV 组件链接进来
# core      : cv::Mat、Vec3d 等基础数据结构
# imgproc   : cvtColor / threshold / findContours / minAreaRect
# imgcodecs : imread
# videoio   : VideoCapture
# highgui   : imshow / waitKey
# calib3d   : solvePnP / Rodrigues（PnP 解算与旋转向量转换都在这个模块）
find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc imgcodecs videoio highgui calib3d)
find_package(fmt REQUIRED)

add_executable(task_1
  src/main.cpp
  src/detector.cpp
  src/solver.cpp
)

target_include_directories(task_1 PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

# 显式链接每个依赖的符号名；fmt 与 OpenCV 均为系统提供的动态库(.so)，
# 运行时可被多个程序共享，不会静态拷贝进可执行文件
target_link_libraries(task_1 PRIVATE
  opencv_core
  opencv_imgproc
  opencv_imgcodecs
  opencv_videoio
  opencv_highgui
  opencv_calib3d
  fmt::fmt
)

target_compile_options(task_1 PRIVATE -Wall -Wextra)
