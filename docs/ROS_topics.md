# Output topics (simulator is a publisher)
## `/drone<id>/altitude`
**Type:** `std_msgs/Float32`

**Description:** Current altitude

## `/drone<id>/camera/image_raw`
**Type:** `sensor_msgs/Image`

**Description:** Image from camera

## `/drone<id>/imu/accel`
**Type:** `geometry_msgs/Vector3`

**Description:** Linear accelerations

## `/drone<id>/imu/gyro`
**Type:** `geometry_msgs/Vector3`

**Description:** Angular velocity

# Input topics (simulator is a subscriber)
## `/drone<id>/rc_channels`
**Type:** `std_msgs/Int32MultiArray`

**Description:** RC-channels as [throttle, roll, pitch, yaw]