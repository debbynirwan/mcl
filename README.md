# mcl
Webots ROS2 Monte Carlo Localizer

## Description
The Monte Carlo Localizer package demonstrates the localization using particle filter.
Given the map of the environment, the package outputs its best pose estimate.
In the example, the robot used is e-puck running in the Webots simulator.

## Supported Versions
| ROS 2 | Webots | webots_ros2 |
|---|---|---|
| Humble, Jazzy | R2025a | 2025.0.0, installed by `rosdep` |
| Lyrical | R2025a | no binary package, build [webots_ros2](https://github.com/cyberbotics/webots_ros2) from source |

Install [Webots](https://cyberbotics.com) first. The first launch takes longer, because Webots downloads the models of the world.

## Build
The following instructions assume that a ROS2 workspace is already set up.
```commandline
rosdep update
rosdep install -i --from-path src --rosdistro $ROS_DISTRO -y
colcon build --packages-select mcl
. install/setup.bash
```

## Execution
After building and installing the package, you can launch the simulation.

### Running Simple Mission
```commandline
ros2 launch mcl mcl_launch.py rviz:=true mission_time:=10
```
mission_time is the time for the robot to bounce in minute, for example `10` or `0.5`.

To see all launch arguments:
```commandline
ros2 launch mcl mcl_launch.py --show-args
```

### Known Issue
On Jazzy, the robot sometimes doesn't move and the log shows `Failed to activate controller : diffdrive_controller`. This is a race condition in the launch file of `webots_ros2_epuck` 2025.0.0, which also happens without this package. Stop the launch and start it again.

### Parameters
You can change the parameters for the motion model, sensor model, or the mcl in the yaml files in the `resource` folder. Build the package again afterwards.

#### Motion Model Parameters
You can specify alpha1, alpha2, alpha3, and alpha4 which will affect the noise generation for rotational and linear speeds. 
In this package, we are using Odometry Motion Model

#### Sensor Model Parameters
For sensor model, the default is using the Likelihood Fields, so you can configure the standard deviation (`likelihood_std_dev`, in meter) to set the fields.
If you choose to use the Beam Model, there are no parameters needed.

#### MCL Parameters
- `adaptive`: using adaptive particle filter (the number of particles vary based on needs)
- `likelihood_model`: to choose the sensor model, true: likelihood fields, false: beam model
- `num_of_particles`: number of particles

For adaptive Particle Filter, there are more parameters that you can change to configure the number of effective particles:
- `epsilon`
- `upper_quantile`
- `min_number_of_particles`
- `max_number_of_particles`

#### Velocity Command
`random_bounce` publishes `TwistStamped` on `/cmd_vel`, or `Twist` on Humble. Set its ROS parameter `stamped_cmd_vel` to override it.

## Test
```commandline
colcon test --packages-select mcl
colcon test-result --verbose
```

## Dependencies
[webots_ros2](https://github.com/cyberbotics/webots_ros2) (`webots_ros2_epuck`)

## Documentation
If you're interested in understanding the details, please read my post [here](https://towardsdatascience.com/particle-filter-localization-with-webots-and-ros2-619ecf0c5f08)

## Issues
Please report issues if you found bugs or raise a Pull Request.
