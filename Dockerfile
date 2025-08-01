# Use Ubuntu ARM64 base for Apple Silicon
FROM --platform=linux/arm64 ubuntu:22.04

ENV DEBIAN_FRONTEND=noninteractive

# Install Python and pip first for better caching of pip installs
RUN apt-get update && apt-get install -y \
    python3 python3-pip python3-dev

# Install Python dependencies early for caching
RUN pip3 install numpy
RUN pip3 install torch

# Install remaining dependencies
RUN apt-get update && apt-get install -y \
    build-essential cmake git libusb-1.0-0-dev \
    libboost-all-dev \
    swig \
    libmsgpack-dev \
    && rm -rf /var/lib/apt/lists/*

# Set up workspace
RUN mkdir -p /workspace
WORKDIR /workspace

# Clone the SDK (using the go1 branch)
RUN git clone -b go1 https://github.com/unitreerobotics/unitree_legged_sdk.git

# Copy custom example_py files (overwrite originals with user modifications)
COPY custom_unitree/example_py/ unitree_legged_sdk/example_py/

# Modify CMakeLists.txt to include pybind11 as suggested by the README
RUN sed -i '14i include_directories(${CMAKE_CURRENT_SOURCE_DIR}/third-party/pybind11/include)' unitree_legged_sdk/python_wrapper/CMakeLists.txt

# Build the SDK for ARM64
RUN cd unitree_legged_sdk && \
    mkdir -p build && \
    cd build && \
    cmake -DPYTHON_BUILD=TRUE \
          -DCMAKE_SYSTEM_PROCESSOR=aarch64 \
          -DPython3_EXECUTABLE=$(which python3) .. && \
    make -j4

# Create the Python modules directory
RUN mkdir -p unitree_legged_sdk/lib/python/amd64

# Copy the built Python module
RUN find unitree_legged_sdk/build -name "*.so" -exec cp {} unitree_legged_sdk/lib/python/arm64/ \;

# Update the Python examples to use the correct path
RUN sed -i 's|sys.path.append.*|sys.path.append("/workspace/unitree_legged_sdk/lib/python/arm64")|' unitree_legged_sdk/example_py/*.py

# Debug helper
RUN echo '#!/bin/bash\necho "Python version:"\npython3 --version\necho ""\necho "Files in build:"\nfind /workspace/unitree_legged_sdk/build -name "*.so"\necho ""\necho "Module files:"\nls -la /workspace/unitree_legged_sdk/lib/python/arm64/\necho ""\necho "Module file info:"\nfile /workspace/unitree_legged_sdk/lib/python/arm64/*.so\necho ""\necho "Python paths:"\npython3 -c "import sys; print(sys.path)"' > /workspace/debug.sh && \
    chmod +x /workspace/debug.sh

# Set environment variables
ENV PYTHONPATH=/workspace/unitree_legged_sdk/lib/python/arm64:$PYTHONPATH

CMD ["/bin/bash"]
