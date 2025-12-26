#!/bin/bash

# Quick build script for Linux/macOS

set -e

echo "Building Linear Kalman Filter project..."

# Check for CMake
if ! command -v cmake &> /dev/null; then
    echo "Error: CMake is not installed. Please install CMake first."
    exit 1
fi

# Create and enter build directory
mkdir -p build
cd build

# Run CMake and build
cmake ..
make

echo "Build complete! Executables are in: ./bin/"
echo ""
echo "To run the programs:"
echo "  ./bin/KalmanFilter    - Kalman filter with gyro and optional accel"
echo "  ./bin/EulerIntegrate  - Baseline Euler integration for comparison"
echo ""
echo "After running, visualize with: python3 plot_euler_angles.py"
