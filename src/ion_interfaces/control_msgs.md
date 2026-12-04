## Control Interface Proposal

## Model predictive controler

### Inputs
| Topic                        | Type                                     | Used for                                                                   |
|------------------------------|------------------------------------------|----------------------------------------------------------------------------|
| /odom                        | nav_msgs/msg/Odometry                    | Vehicle state: x, y, yaw (from quaternion), vx, vy, yaw rate               |
| /waypoints                   | custom_msg/msg/ReferenceTrajectory       | Planner centerline; reference builder adds velocity profile and curvature  |                                                   |


### Outputs
| Topic                        | Type                                             | Used for                                                |
|------------------------------|--------------------------------------------------|---------------------------------------------------------|
| /cmd_ackermann               | ackermann_msgs/msg/AckermannDriveStamped         | Applied command: steering angle, speed / acceleration   |

## Speed controler

### Inputs
| Topic                        | Type                                     | Used for                                                                   |
|------------------------------|------------------------------------------|----------------------------------------------------------------------------|
| /odom                        | nav_msgs/msg/Odometry                    | Vehicle state: x, y, yaw (from quaternion), vx, vy, yaw rate               |
| /cmd_vel                     | geometry_msgs/msg/Twist                  | Read reference velocity                                                    |

### Outputs
| Topic                        | Type                                     | Used for                                                                   |
|------------------------------|------------------------------------------|----------------------------------------------------------------------------|
| /cmd_ackermann               | ackermann_msgs/msg/AckermannDriveStamped | Applied command: steering angle, speed / acceleration                      |



