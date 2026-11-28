#!/bin/bash

# Directory containing this script (docker/) and the repo root above it
SCRIPT_PATH=$(dirname $(realpath "$0"))
PARENT_PATH=$(dirname "$SCRIPT_PATH")

build_docker_image()
{
    LOG="Building Docker image spartan:latest ..."
    print_debug

    # Fresh build:        ./build.sh --no-cache
    # With Gazebo sim:    ./build.sh --build-arg WITH_SIM=1
    # Cross-build on PC:  PLATFORM=linux/arm64 ./build.sh   (needs docker buildx + qemu)
    if [ -n "$PLATFORM" ]; then
        sudo docker buildx build --platform "$PLATFORM" --load \
            -f $SCRIPT_PATH/Dockerfile -t spartan:latest $PARENT_PATH "$@"
    else
        sudo docker image build -f $SCRIPT_PATH/Dockerfile -t spartan:latest $PARENT_PATH "$@"
    fi
}

create_shared_folder()
{
    if [ ! -d "$HOME/spartan/shared/ros2" ]; then
        LOG="Creating $HOME/spartan/shared/ros2 ..."
        print_debug
        mkdir -p $HOME/spartan/shared/ros2
    fi
}

print_debug()
{
    echo ""
    echo $LOG
    echo ""
}

create_shared_folder
build_docker_image "$@"
