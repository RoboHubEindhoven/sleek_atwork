# Sleek_vision
### Optional 📷 Hardware & Driver Setup
- [ ] **Hardware:** Physical Intel RealSense camera (Tested with `RealSense D435`).
- [ ] **Host Driver:** Install the [librealsense](https://github.com/realsenseai/librealsense) library on your host OS.
> [!NOTE]  
> **Simulation Mode:** The vision system is currently set to **spoof mode**. This allows the system to run without the physical camera for testing purposes.

## Running
### Environment
- [Pixi](https://pixi.sh):  
    - Install env: `pixi install`
    - Enter the environment: `pixi shell`
    - Run predefined tasks: `pixi run`
        - For example: `pixi run vision`
        - Some tasks might need to be ran twice if you haven't build before

### Launch file
- Normal use: `ros2 launch sleek_vision vision_launch.xml`
- Arguments:
    - Use spoofed realsense camera: `spoof_cam:={BOOLEAN}`
    - Skip tf transform: `skip_tf:={BOOLEAN}`
    - For example: `ros2 launch sleek_vision vision_launch.xml spoof_cam:=True skip_tf:=True`

### Manual
- Service: `ros2 run sleek_vision service`
- Model: `ros2 run sleek_vision model {spoof_cam} {skip_tf}`
    - Arguments can be left out
- Request objects: `ros2 run sleek_vision get_objects`