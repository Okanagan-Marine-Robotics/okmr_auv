# UBC Okanagan Marine Robotics AUV Software

## Overview

This repository contains the software for the UBC Okanagan Marine Robotics AUVs.

ROS 2 (Jazzy) is heavily utilized for inter-process communication, software configuration, and package management. We also utilize Devcontainers to ensure a consistent development environment across all machines.

Other software libraries used are dependent on specific packages. eg.

* `okmr_object_detection` uses PyTorch and ONNX
* `okmr_controls` uses Eigen
* `okmr_mapping` uses PCL

### Package Structure

The codebase is organized into different ros2 packages, with each one containing code related to a
specific area of the system. For example:

* `okmr_controls`: PID related code
* `okmr_navigation`: Navigation and movement coordination
* `okmr_automated_planner`: High level decision making state machines
* `okmr_sim`: Unity-based simulator bridge and Unity project

Check the specific README.md files inside each package for more details.

## Getting Started

We use **VS Code Devcontainers** to manage dependencies. This ensures a consistent ROS 2 environment without manual installation of most ROS dependencies on your host.

### Prerequisites

1. **VS Code**: [Download here](https://code.visualstudio.com/)
2. **Docker Desktop**: [Download here](https://www.docker.com/products/docker-desktop/)
3. **VS Code Dev Containers Extension**: Install `ms-vscode-remote.remote-containers` from the VS Code Marketplace.
4. **Unity `6000.5.11f1`** (for the simulator): install through Unity Hub on your host machine.

### Installation

#### Windows Users
1. **Open your WSL terminal (e.g., Ubuntu).**
2. **Clone the repository into your WSL home directory.**

```bash
cd ~
git clone --recursive https://github.com/Okanagan-Marine-Robotics/okmr_auv.git
cd okmr_auv

```

3. **Open in Devcontainer**:
* Open the folder in VS Code:
```bash
code .

```

* Press `F1` and select **"Dev Containers: Reopen in Container"**.

*Note: The first launch can take a few minutes while the development image is built.*

3. **Build the Workspace**:
Inside the VS Code integrated terminal:
```bash
# Build all packages
colcon build --symlink-install

# Source the environment
source install/setup.bash

```

#### Linux Users

1. **Clone the Repository**:
```bash
git clone --recursive https://github.com/Okanagan-Marine-Robotics/okmr_auv.git
cd okmr_auv

```

2. **Open in Devcontainer**:
* Open the folder in VS Code:
```bash
code .

```

* Press `F1` and select **"Dev Containers: Reopen in Container"**.

*Note: The first launch can take a few minutes while the development image is built.*

3. **Build the Workspace**:
Inside the VS Code integrated terminal:
```bash
# Build all packages
colcon build --symlink-install

# Source the environment
source install/setup.bash

```


### Running the Simulator

The default simulator is Unity-based. It lives in the `ros2_ws/src/okmr_sim` submodule, with the Unity project at `ros2_ws/src/okmr_sim/unity/OgopogoSim`.

The ROS side only runs the simulator bridge. The vehicle exists while the Unity project is in Play mode.

1. **Source the workspace and start the bridge inside the container:**
```bash
source install/setup.bash
ros2 launch okmr_sim sim.launch.py

```

2. **Start the Unity side on the host:** open `ros2_ws/src/okmr_sim/unity/OgopogoSim` in Unity `6000.5.11f1` and enter Play mode. Unity connects to the bridge at `127.0.0.1:30052`.

On macOS, run the ROS container with `-p 30052:30052` so the host Unity editor can reach the bridge. On Linux, the devcontainer's `--net=host` setup works directly.

See [the okmr_sim README](ros2_ws/src/okmr_sim/README.md) for scene setup, headless operation, topics, and current limitations. Stonefish is still present in the tree as legacy, but it is no longer the default simulator.

## Controls Hierarchy

The overall system is designed in a layered manner, with L5 systems making high level decisions,
and every system below that being a step in the chain that makes the L5 systems request a reality.

Refresh / processing rate is the main factor that determines what layer a subsystem is in. The slower, the higher the layer.

This also strongly defines what programming language the code should be written in.

* **L5 = Mission Plan** (e.g., root state machine in Automated Planner) ~30 second period
* **L4 = Behavior Logic** (specific task state machines, motion planner) ~5 second period
* **L3 = Action Coordinators and Perception** (navigator, mapper, object detection, system health) 5-20hz
* **L2 = PID manager and Action Executors** 20-200hz
* **L1 = PID controllers** ~200hz
* **L0 = Hardware I/O** (motor/sensor interfaces) ~200hz

### System Diagram

![System Diagram](/diagrams/SystemDiagram.png)
