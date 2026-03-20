#!/bin/bash

# Copyright (C) 2025  RoboHub Eindhoven
#
# This program is free software; you can redistribute it and/or
# modify it under the terms of the GNU General Public License
# version 2 as published by the Free Software Foundation.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.

# Colors for output
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

# Configuration
MODE=""
DEBUG_MODE=false
DEBUG_COMPONENTS=()
use_sim_time=true

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
INTERNAL_MODE=false

# Function to print usage
print_usage() {
    echo -e "${GREEN}Sleek Container Manager${NC}"
    echo ""
    echo "Usage:"
    echo "  ./run_containers.sh [MODE] [OPTIONS]"
    echo ""
    echo "Modes:"
    echo -e "  ${YELLOW}virtual, v${NC}            - Run full simulation stack"
    echo -e "  ${YELLOW}debug, d${NC}              - Run debug mode with specific components"
    echo ""
    echo "Debug Usage:"
    echo "  ./run_containers.sh debug [sim] [components...]"
    echo "  ./run_containers.sh d [s|h] [components...]"
    echo ""
    echo "Debug Targets:"
    echo -e "  ${YELLOW}simulation, sim, s${NC}    - Debug in simulation mode"
    echo "" 
    echo "Debug Components:"
    echo -e "  ${YELLOW}slam, s${NC}               - SLAM system"
    echo -e "  ${YELLOW}nav, navigation, n${NC}    - Localization + Nav2"
    echo -e "  ${YELLOW}bt, behavior, b${NC}       - Behavior Tree + Task Planner"
    echo ""
    echo "Other Options:"
    echo -e "  ${YELLOW}-r, --running${NC}         - Show all running Sleek containers"
    echo -e "  ${YELLOW}-x, --stop${NC}            - Stop all Sleek containers"
    echo -e "  ${YELLOW}-h, --help${NC}            - Show this help message"
    echo ""
    echo "Examples:"
    echo "  ./run_containers.sh virtual"
    echo "  ./run_containers.sh debug sim nav bt"
    echo "  ./run_containers.sh d s n b"
}

# Function to show running containers
show_running() {
    echo -e "${GREEN}Running Sleek containers:${NC}"
    docker ps --filter "name=sleek" --format "table {{.ID}}\t{{.Names}}\t{{.Status}}"
}

# Function to stop all containers
stop_all() {
    echo -e "${YELLOW}Stopping all Sleek containers...${NC}"
    docker stop $(docker ps -q --filter "name=sleek") 2>/dev/null
    echo -e "${GREEN}All containers stopped.${NC}"
}

# Handle utility commands BEFORE terminal relaunch
case "$1" in
    -r|--running)
        show_running
        exit 0
        ;;
    -x|--stop)
        stop_all
        exit 0
        ;;
    -h|--help)
        print_usage
        exit 0
        ;;
esac

# Check if running in internal mode
for arg in "$@"; do
    if [ "$arg" = "--internal-terminal" ]; then
        INTERNAL_MODE=true
        break
    fi
done

# Detect terminal emulator
TERMINAL_CMD=""
if which gnome-terminal >/dev/null 2>&1; then
    TERMINAL_CMD="gnome-terminal"
elif which konsole >/dev/null 2>&1; then
    TERMINAL_CMD="konsole"
elif which ptyxis >/dev/null 2>&1; then
    TERMINAL_CMD="ptyxis"
else
    echo -e "${RED}[ERROR] No supported terminal emulator found${NC}"
    exit 1
fi

# Relaunch inside dedicated controller terminal once
if ! $INTERNAL_MODE; then
    # Build argument string
    args_string=""
    for arg in "$@"; do
        args_string="$args_string \"$arg\""
    done
    
    exec $TERMINAL_CMD --title="Sleek Control" -- bash -c "cd '$SCRIPT_DIR' && ./run_containers.sh --internal-terminal $args_string; exec bash"
fi

# Remove internal flag from args
new_args=()
for arg in "$@"; do
    if [ "$arg" != "--internal-terminal" ]; then
        new_args+=("$arg")
    fi
done
set -- "${new_args[@]}"

# Function to open tabs in the current terminal
run_in_new_tab() {
    local name="$1"
    local cmd="$2"
    
    if [ "$TERMINAL_CMD" = "gnome-terminal" ]; then
        gnome-terminal --tab --title="$name" -- bash -c "echo -e 'Starting: $name\n'; $cmd; exec bash" &
    elif [ "$TERMINAL_CMD" = "konsole" ]; then
        konsole --new-tab -p tabtitle="$name" --noclose --workdir "$PWD" -e bash -c "echo -e 'Starting: $name\n'; $cmd; exec bash" &
    elif [ "$TERMINAL_CMD" = "ptyxis" ]; then
        ptyxis --tab --title="$name" -- bash -c "echo -e 'Starting: $name\n'; $cmd; exec bash" &
    fi
    sleep 0.5
}

# xhost for GUI
if which xhost > /dev/null; then
   xhost +local:host &>/dev/null
else
    echo -e "${YELLOW}[WARNING] xhost couldn't be set${NC}"
fi

# Parse arguments
if [ $# -eq 0 ]; then
    print_usage
    exit 0
fi

case "$1" in
    virtual|sim|v)
        MODE="virtual"
        use_sim_time=true
        ;;
    debug|d)
        DEBUG_MODE=true
        shift
        if [ $# -eq 0 ]; then
            echo -e "${RED}Error: Debug mode requires sim specification${NC}"
            print_usage
            exit 1
        fi
        
        # Parse debug target (sim or hardware)
        case "$1" in
            sim|s|simulation)
                MODE="debug_sim"
                use_sim_time=true
                ;;
            *)
                echo -e "${RED}Error: Invalid debug target. Use 'sim'${NC}"
                exit 1
                ;;
        esac
        shift
        
        # Parse debug components
        while [ $# -gt 0 ]; do
            case "$1" in
                slam|s)
                    DEBUG_COMPONENTS+=("slam")
                    ;;
                nav|navigation|n)
                    DEBUG_COMPONENTS+=("nav")
                    ;;
                bt|behavior|b)
                    DEBUG_COMPONENTS+=("bt")
                    ;;
                *)
                    echo -e "${YELLOW}Warning: Unknown component '$1' ignored${NC}"
                    ;;
            esac
            shift
        done
        ;;
    *)
        echo -e "${RED}Error: Invalid mode '$1'${NC}"
        print_usage
        exit 1
        ;;
esac

# Stop all running containers before starting
echo -e "${YELLOW}Stopping existing containers...${NC}"
docker stop $(docker ps -q) 2>/dev/null
wait

# Start base containers based on mode
echo -e "${GREEN}Starting mode: $MODE${NC}"

# Function to start simulation base
start_sim_base() {
    echo -e "${YELLOW}Starting simulation base...${NC}"
    docker compose up -d overlay-sim &
    wait
    sleep 2
    run_in_new_tab "Gazebo" "docker exec -it sleek-overlay-sim-1 /bin/bash -c '/entrypoint.sh ros2 launch sleek_gazebo gazebo.launch.py; exec bash'"
    # run_in_new_tab "Vision" "cd sleek_vision && pixi run vision"
}

# Function to start SLAM
start_slam() {
    echo -e "${YELLOW}Starting SLAM...${NC}"
    docker compose up -d overlay-nav &
    wait
    sleep 1
    run_in_new_tab "SLAM" "docker exec -it sleek-overlay-nav-1 bash -c '/entrypoint.sh ros2 launch sleek_navigation online_async_launch.py use_sim_time:=$use_sim_time; exec bash'"
}

# Function to start Navigation
start_nav() {
    echo -e "${YELLOW}Starting Navigation...${NC}"
    docker compose up -d overlay-nav &
    wait
    sleep 1
    run_in_new_tab "Localization" "docker exec -it sleek-overlay-nav-1 bash -c '/entrypoint.sh ros2 launch sleek_navigation localization.launch.py use_sim_time:=$use_sim_time; exec bash'"
    run_in_new_tab "Nav2" "docker exec -it sleek-overlay-nav-1 bash -c '/entrypoint.sh ros2 launch sleek_navigation nav2.launch.py use_sim_time:=$use_sim_time; exec bash'"
}

# Function to start Behavior Tree
start_bt() {
    echo -e "${YELLOW}Starting Behavior Tree...${NC}"
    docker compose up -d overlay-bt &
    wait
    sleep 1
    run_in_new_tab "BT_Server" "docker exec -it sleek-overlay-bt-1 bash -c '/entrypoint.sh ros2 launch sleek_behavior_tree bt_executor.launch.xml; exec bash'"
    run_in_new_tab "Task_Planner" "docker exec -it sleek-overlay-bt-1 bash -c '/entrypoint.sh ros2 run sleek_task_planner task_planner_node -h; exec bash'"
    run_in_new_tab "Teleop Task Planner" "docker exec -it sleek-overlay-bt-1 bash -c '/entrypoint.sh ros2 run sleek_task_planner demo_teleop_node'"
}

# Execute based on mode
case "$MODE" in
    virtual)
        start_sim_base
        sleep 2
        start_nav
        sleep 1
        start_bt
        ;;
    debug_sim)
        start_sim_base
        sleep 2
        for component in "${DEBUG_COMPONENTS[@]}"; do
            case "$component" in
                slam) start_slam ;;
                nav) start_nav ;;
                bt) start_bt ;;
            esac
            sleep 1
        done
        ;;
esac

echo -e "${GREEN}Done! All containers started.${NC}"
echo -e "${YELLOW}Close the Sleek Control terminal window to dismiss all tabs at once.${NC}"
