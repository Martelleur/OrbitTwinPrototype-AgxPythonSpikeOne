# Setup


## Set up AGX

run `call C:\opt\ros2-algoryx\install\local_setup.bat`

run `"C:\Users\Vimotek-WS2\AppData\Local\Algoryx\AGX-2.40.1.3\setup_env.bat"`


## Lidar demo

run `call .venv\Scripts\activate`

run `call C:\opt\ros2-algoryx\install\local_setup.bat`

run `"C:\Users\Vimotek-WS2\AppData\Local\Algoryx\AGX-2.40.1.3\setup_env.bat"`

run `sim_lidar_ros.py`

## Ros Commands

run `call C:\opt\ros2-algoryx\install\local_setup.bat`

**Get node info**
`ros2 node info /agx_lidar_pub -s`

**Get type**:
`ros2 interface show sensor_msgs/msg/PointCloud2`

**Get help**

`ros2 -h`

`ros2 <command> -h`


## Start ROS Visualization for debuggin with visualization

run `call C:\opt\ros2-algoryx\install\local_setup.bat`

run `rviz`
"# OrbitTwinPrototype-AgxPythonSpikeOne" 
