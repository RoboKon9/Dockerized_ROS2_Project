#Ubuntu 22.04 and ROS 2 Humble base image
FROM ros:humble-ros-base-jammy

#NON-Interactive prompts during package installs
ENV DEBIAN_FRONTEND=noninteractive

# Install necessary packages and ROS 2 components
RUN apt-get update && apt-get install -y \
    #install ROS 2 Humble (desktop variant)
    ros-humble-desktop \ 
    #install xacro
    ros-humble-xacro \
    #shell auto-completion
    python3-argcomplete \ 
    #colcon 
    python3-colcon-common-extensions\ 
    #install C++ Eigen library for linear algebra
    libeigen3-dev\ 
    #install yaml-c++ library
    libyaml-cpp-dev\ 
    #install rviz_visual_tools
    ros-humble-rviz-visual-tools\ 
    && apt-get clean
#Specify working directory
WORKDIR /tech_assess_ws
# Use bash shell for subsequent commands
SHELL ["/bin/bash", "-c"]
# Source ROS setup when a new shell starts 
RUN echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc

# Default command
CMD ["bash"]

