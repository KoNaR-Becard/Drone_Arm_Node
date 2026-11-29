# Drone Arm Node (`drone_arm_node`)

ROS 2 Jazzy C++ node for PX4 sensor verification and low-throttle motor bench testing via uXRCE-DDS.

## Sequence of Operation

1. **Sensor Verification:** Subscribes to PX4 telemetry topics (`/fmu/out/...`), checks active sensors (IMU, battery, external sensors), and prints a status report to the console.
2. **Arming:** Switches the flight controller to Offboard mode and arms the drone (`VEHICLE_CMD_COMPONENT_ARM_DISARM`).
3. **Motor Test (1%):** Sets actuator output to `1%` (`0.01`) throttle to verify motor response.
4. **Motor Stop & Disarm:** Cuts motor throttle back to `0%` and disarms the drone.

> **Safety Notice:** Always remove all propellers and secure the frame before running this node on physical hardware.
