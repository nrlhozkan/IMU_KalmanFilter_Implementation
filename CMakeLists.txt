cmake_minimum_required(VERSION 3.10)
project(IMU_KalmanFilter_Implementation)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Find required packages
find_package(matio REQUIRED)
find_package(Eigen3 REQUIRED)

# Add executables
add_executable(KalmanFilter KalmanFilter.cpp)
target_link_libraries(KalmanFilter matio Eigen3::Eigen)

add_executable(EulerIntegrate EulerIntegrate.cpp)
target_link_libraries(EulerIntegrate matio)

# Create bin directory for output
set_target_properties(
    KalmanFilter EulerIntegrate
    PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
)
