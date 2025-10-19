# Informed RRT* Path Planning

This project is an implementation of the **Informed RRT*** path planning algorithm in C. It is designed to find an optimal path for a point robot in a 2D environment containing randomly generated convex polygonal obstacles. The visualization is handled using OpenCV.

## Future Work: HLS Migration for Zynq

This software is designed with the future goal of migrating key components to hardware using High-Level Synthesis (HLS) for deployment on an FPGA-based platform, such as the Xilinx Zynq UltraScale+ MPSoC. The intention is to accelerate computationally intensive modules to achieve significant improvements in real-time performance. 

The primary candidates for hardware acceleration are:
- Distance calculations (`distance.c`)
- Nearest neighbor search (`nearest_node_search.c`)
- Collision detection (`collision_detect.c`)

By implementing the core logic in C, the project maintains high compatibility with HLS tools like Vitis HLS, facilitating a smoother transition from software to a hardware/software co-design.

## Features

- **Informed RRT***: Utilizes an intelligent sampling strategy within an elliptical region to quickly converge to an optimal path once an initial solution is found.
- **Standard RRT***: Can be configured to use the standard RRT* algorithm for comparison.
- **Collision Detection**: Implements line-segment intersection checks to ensure paths are free of collisions with convex polygonal obstacles.
- **Visualization**: Provides a real-time visualization of the growing RRT tree, sampled points, obstacles, and the final path using the OpenCV library.
- **Configurability**: Key parameters such as the map dimensions, number of iterations, start/goal positions, and obstacle count can be easily modified in a configuration file.

## Requirements

- `gcc` (or a compatible C compiler)
- `g++` (or a compatible C++ compiler)
- `make`
- `OpenCV` (version 4.x is recommended)

## Building and Running

1.  **Install Dependencies**:
    Make sure you have `build-essential` and `OpenCV` installed. On a Debian-based system (like Ubuntu), you can install them with:
    ```bash
    sudo apt-get update
    sudo apt-get install build-essential libopencv-dev
    ```

2.  **Compile the Project**:
    Navigate to the project's root directory and run the `make` command. This will compile the source files and create an executable named `informed_rrt_star` in the `output` directory.
    ```bash
    make
    ```

3.  **Run the Executable**:
    Execute the compiled program to start the path planning simulation.
    ```bash
    ./output/informed_rrt_star
    ```
    An OpenCV window will open, showing the RRT* algorithm in action.

4.  **Clean Up**:
    To remove the compiled object files and the executable, run:
    ```bash
    make clean
    ```

## Code Structure

- **`main.c`**: The main entry point of the application. It initializes the configuration, obstacles, and the RRT* algorithm, then runs the main loop and handles visualization.
- **`rrt_star.c/h`**: The core implementation of the RRT* and Informed RRT* algorithms.
- **`informed_sampling.c/h`**: Implements the elliptical sampling domain for Informed RRT*.
- **`random_sampling.c/h`**: Implements standard uniform sampling for the basic RRT*.
- **`rewire.c/h`**: Contains the `ChooseParent` and `Rewire` procedures, which are essential for finding the optimal path in RRT*.
- **`nearest_node_search.c/h`**: Functions for finding the nearest node in the tree and searching for nodes within a given radius.
- **`extend_node.c/h`**: The `steer` function, which generates a new node by extending from an existing node towards a sampled point.
- **`collision_detect.c/h`**: Collision checking logic to determine if a path segment intersects with any obstacles.
- **`obstacle.c/h`**: Generates random convex polygonal obstacles within the environment.
- **`distance.c/h`**: Utility functions for various distance calculations (e.g., point-to-segment).
- **`config.c/h`**: Defines and provides the default configuration for the algorithm (map size, iterations, etc.).
- **`visualize.cpp/h`**: C++ code that uses OpenCV to render the simulation. It is linked with the C code via `extern "C"`.
- **`Makefile`**: The build script for compiling and linking the project.

## Configuration

The algorithm's parameters can be adjusted in `config.c`. The `get_default_config()` function allows you to change:
- Map dimensions (`x_max`, `y_max`)
- Maximum iterations and node count
- RRT* step size and rewire radius
- Number of obstacles
- Start and goal node positions