# Robust Single Object Tracking and Following by Fusion Strategy

## Overview
This repository contains the code for the ICINCO 2023 paper [Robust Single Object Tracking and Following by Fusion Strategy](https://aurova-projects.github.io/tracker_fusion/). The code has been implemented with ROS Noetic in Ubuntu 20.04. 

## Installation instructions

### Requirements to use application:
These repository has migrated to ROS 2, the version of ROS 1 is in the main branch.
- System requirements: Ubuntu 24.04 and ROS Jazzy. 
- Local libraries: [lib_planning](https://github.com/AUROVA-LAB/lib_planning).
```
cd INSTALLATION/PATH/LIBRARIES
git clone https://github.com/AUROVA-LAB/lib_planning
cd lib_planning/
mkdir build
cd build
cmake .. 
make
sudo make install
```
- External ROS packages: 
```
sudo apt-get install ros-jazzy-ackermann-\* ros-jazzy-robot-state-\* ros-jazzy-xacro 
```
- Local ROS packages: [robot_blue](https://github.com/AUROVA-LAB/robot_blue), [aurova_preprocessed](https://github.com/AUROVA-LAB/aurova_preprocessed), [aurova_detections](https://github.com/AUROVA-LAB/aurova_detections), and [aurova_planning](https://github.com/AUROVA-LAB/aurova_planning).
```
cd PATH/TO/aurova_ws/src
git clone https://github.com/AUROVA-LAB/applications --branch ros2
git clone https://github.com/AUROVA-LAB/robot_blue --branch ros2
git clone https://github.com/AUROVA-LAB/aurova_preprocessed --branch ros2
git clone https://github.com/AUROVA-LAB/aurova_detections --branch ros2
git clone https://github.com/AUROVA-LAB/aurova_planning --branch ros2

cd ..
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release --packages-up-to app_tracker_fusion 
```
- Image trackers
```
cd PATH/TO/aurova_ws/src/aurova_detections/image_trackers_ouster
docker build -t aurova_image_tracker:jazzy .
```

### Docker usage
In `applications` there is a Dockerfile for installation in other OS. Download the local packages (checkout the ros2 branch), and build the docker image:
```
  cd /PATH/TO/aurova_ws/applications
  docker build -t ros2-jazzy .
```

Run the Docker image, sharing the correspondig directories:
```
docker run --rm --gpus all --ipc=host --ulimit memlock=-1 --ulimit stack=67108864 -it --privileged -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix:rw -v /dev:/dev -v /PATH/TO/aurova_ws:/home/ubuntu/aurova_ws -v /PATH/TO/rosbag:/PATH/TO/rosbag --name ros2-jazzy ros2-jazzy
```

For opening a new terminal in the docker:
```
docker exec -it ros2-jazzy /ros_entrypoint.sh "/bin/bash"
```

## Usage

1. **Run Docker Images**:

  - For the image trackers:
    ```
    sudo docker run --rm --gpus all --ipc=host --ulimit memlock=-1 --ulimit stack=67108864 --net host -it aurova_image_tracker:jazzy
    ```
  - We do not migrated the point cloud tracker to ROS 2 as it didn't improve the performance. 

2. **Launch ROS Nodes**:
    - Offline mode:
      ```
      roslaunch app_tracker_fusion nav_follow_offline.xml
      ```

    - Online mode:
      ```
      roslaunch app_tracker_fusion nav_follow_online.xml
	    ```

## Citation
If you find our code or papers useful, please cite:
```
@conference{olivas2023robust,
  author={Alejandro Olivas. and Miguel Muñoz{-}Bañón. and Edison Velasco. and Fernando Torres.},
  title={Robust Single Object Tracking and Following by Fusion Strategy},
  booktitle={Proceedings of the 20th International Conference on Informatics in Control, Automation and Robotics - Volume 1: ICINCO},
  year={2023},
  pages={624-631},
  publisher={SciTePress},
  organization={INSTICC},
  doi={10.5220/0012178900003543},
  isbn={978-989-758-670-5},
  issn={2184-2809},
}
```
