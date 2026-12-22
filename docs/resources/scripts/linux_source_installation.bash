#!/bin/bash

set -e

if (( $EUID == 0 )); then
    shopt -s expand_aliases
    alias sudo=''
fi

if !(locale | grep -e 'utf8' -e 'UTF-8') >/dev/null 2>&1; then

##LINUX_SOURCE_LOCALE
locale  # check for UTF-8

sudo apt update && sudo apt install -y locales
# Any UTF-8 locale will work. Using en_US as an example
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8
##!

locale

fi

##LINUX_SOURCE_UBUNTU_UNIVERSE
apt-cache policy | grep universe

# This should print something similar to:
#
#  500 http://us.archive.ubuntu.com/ubuntu resolute/universe amd64 Packages
# release v=26.04,o=Ubuntu,a=resolute,n=resolute,l=Ubuntu,c=universe,b=amd64
#
# Otherwise run

sudo apt install -y software-properties-common
sudo add-apt-repository universe -y
##!

##LINUX_SOURCE_KEYSTORE
sudo apt update && sudo apt install -y curl gnupg lsb-release
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
##!

##LINUX_SOURCE_REPO_SOURCELIST
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(source /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
##!

##LINUX_SOURCE_ROS2_DEPS
sudo apt update && sudo apt install -y \
    build-essential \
    cmake \
    git \
    python3-colcon-common-extensions \
    python3-flake8 \
    python3-flake8-blind-except \
    python3-flake8-builtins \
    python3-flake8-class-newline \
    python3-flake8-comprehensions \
    python3-flake8-deprecated \
    python3-flake8-docstrings \
    python3-flake8-import-order \
    python3-flake8-quotes \
    python3-pip \
    python3-pytest \
    python3-pytest-cov \
    python3-pytest-repeat \
    python3-pytest-rerunfailures \
    python3-rosdep \
    python3-setuptools \
    python3-vcstool \
    wget
##!

##LINUX_SOURCE_CLONE_ROS2_REPOS
mkdir -p ~/vulcanexus_lyrical/src
cd ~/vulcanexus_lyrical
wget https://raw.githubusercontent.com/ros2/ros2/lyrical/ros2.repos
vcs import src < ros2.repos
##!

##LINUX_SOURCE_DOWN_ROS2_DEPS
sudo apt upgrade -y
sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src -y --skip-keys "fastcdr rti-connext-dds-7.7.0 urdfdom_headers"
##!

##LINUX_SOURCE_CLONE_VULCA
cd ~
cd vulcanexus_lyrical

# Remove ROS 2 packages overridden by Vulcanexus
rm -rf \
    src/eProsima/foonathan_memory_vendor/ \
    src/ros2/rmw_fastrtps/ \
    src/ros2/rosidl_dynamic_typesupport_fastrtps

# Get Vulcanexus sources
wget https://raw.githubusercontent.com/eProsima/vulcanexus/lyrical/vulcanexus.repos
wget https://raw.githubusercontent.com/eProsima/vulcanexus/lyrical/colcon.meta
vcs import --force src < vulcanexus.repos

# Avoid compilation of some documentation and demo packages
touch src/eProsima/Vulcanexus/docs/COLCON_IGNORE
touch src/eProsima/Vulcanexus/code/COLCON_IGNORE

# Skip Rust rosidl generators (not used by Vulcanexus). Workaround for
# https://github.com/ros2-rust/rosidl_rust/issues/19: rosidl_generator_rs
# rejects IDL files outside msg/srv/action folders, breaking shapes_demo_typesupport.
find src -type d \( -name 'rosidl_generator_rs' -o -name 'rosidl_typesupport_rs' \) \
    -exec touch {}/COLCON_IGNORE \;
##!

##LINUX_SOURCE_VULCA_DEPS
# Fast DDS Monitor and Shapes Demo require Qt6 on Ubuntu Resolute.
# Install the QML modules as well so the Monitor can run after compilation.
sudo apt update && sudo apt install -y \
    libasio-dev \
    libdocopt-dev \
    libengine-pkcs11-openssl \
    liblog4cxx-dev \
    liblz4-dev \
    libp11-dev \
    libssl-dev \
    libtinyxml2-dev \
    libxerces-c-dev \
    libyaml-cpp-dev \
    libzstd-dev \
    openjdk-8-jdk \
    python3-sphinx \
    python3-sphinx-rtd-theme \
    libxcb-cursor0 \
    qml6-module-qt-labs-folderlistmodel \
    qml6-module-qt-labs-settings \
    qml6-module-qt5compat-graphicaleffects \
    qml6-module-qtcharts \
    qml6-module-qtqml \
    qml6-module-qtqml-models \
    qml6-module-qtqml-workerscript \
    qml6-module-qtquick \
    qml6-module-qtquick-controls \
    qml6-module-qtquick-dialogs \
    qml6-module-qtquick-layouts \
    qml6-module-qtquick-shapes \
    qml6-module-qtquick-templates \
    qml6-module-qtquick-window \
    qt6-base-dev \
    qt6-charts-dev \
    qt6-declarative-dev \
    qt6-svg-dev \
    swig4.1
##!

##LINUX_SOURCE_VULCA_COMPILE
cd ~/vulcanexus_lyrical
colcon build
##!
