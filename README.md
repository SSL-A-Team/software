# software

## Gettings Started

**Note:** The following instructions are written assuming you are using Bash as your shell. The file extension of the setup scripts may be different if you are using a different shell. (`.bash`, `.sh`, and `.zsh` are available)

1. Install ROS 2

   Follow the [instructions for ROS 2 Jazzy](http://docs.ros.org/en/jazzy/Installation.html) for your system.

1. Initialize rosdep dependency manager

   ```bash
   sudo rosdep init
   rosdep update
   ```

1. Make a ROS workspace and clone our repo

   ```bash
   mkdir ateam_ws
   cd ateam_ws
   mkdir src
   cd src
   git clone --recursive git@github.com:SSL-A-Team/software.git
   ```

1. Install our ROS dependencies

   ```bash
   # Source underlay if you haven't already in this terminal
   source /opt/ros/jazzy/setup.bash
   # In the ateam_ws directory
   rosdep install --from-paths . --ignore-src -y
   ```

1. Install our non-ROS dependencies

   ```bash
   # Source underlay if you haven't already in this terminal
   source /opt/ros/jazzy/setup.bash
   # In the ateam_ws directory
   ./src/software/ateam_ui/install_deps.sh

   sudo apt install python3-clang net-tools
   ```
   <!-- TODO(braulicm): Add custom rosdep keys file -->

1. Build the code

   ```bash
   # Source underlay if you haven't already in this terminal
   source /opt/ros/jazzy/setup.bash
   # In the ateam_ws directory
   colcon build
   ```

1. [Optionally] Run the tests

   ```bash
   # Source underlay if you haven't already in this terminal
   source /opt/ros/jazzy/setup.bash
   # In the ateam_ws directory
   colcon test && colcon test-result --verbose
   ```

**Note:** You'll need to source both the underlay (`/opt/ros/jazzy/setup.bash`) and our workspace's overlay (`ateam_ws/install/setup.bash`) in every terminal session before running any of our code.

## Running In Simulation

Our software can be run against [the yass simulator](https://github.com/SSL-A-Team/yass). These instructions should work to get everything set up and running in simulation.

Installation instructions for yass are available in the yass [readme](https://github.com/SSL-A-Team/yass/blob/main/README.md).

### Starting Simulation Stack

We have a convenient launch file for starting up the complete stack with the simulator.

```bash
ros2 launch ateam_bringup bringup_simulation.launch.py
```

This will start the simlator, game controller, and our full autonomous gameplay stack at one. Launch arguments are available to disable starting up certain components.

**Note:** If you notice issues receiving vision messages from the simulator, or if vision messages are coming in at an unexpectedly low rate, you may need to enable multicast on your loopback interface. We have a script for that:

```bash
ros2 run ateam_bringup enable_loopback_multicast.sh
```

**Note:** If you get a permission error regarding Docker launching (game controller), you need to add you user to the docker permission group.

> [docker-2] docker: permission denied while trying to connect to the Docker daemon socket at unix:///var/run/docker.sock: Head "http://%2Fvar%2Frun%2Fdocker.sock/_ping": dial unix /var/run/docker.sock: connect: permission denied

```bash
sudo usermod -aG docker $USER
# you need to log out and log back in after this command. On some Ubuntu 24.04 LTS, you need a full reboot.
```

#### Running Two Gameplay Stacks for Self-Scrimmaging.

You can run two instances of our gameplay stack against the same simulator to run simulated self-scrimmages. Just remember to set the team names in the game controller to be different teams.

**Note:** Currently, only one instance of our UI can be run at a time, so the second gameplay stack runs headless.

```bash
# In the first terminal
ros2 launch ateam_bringup bringup_simulation.launch.py

# In the second terminal
ros2 launch ateam_bringup bringup_simulation.launch.py start_sim:=false start_gc:=false start_ui:=false team_name:=Unknown
```
