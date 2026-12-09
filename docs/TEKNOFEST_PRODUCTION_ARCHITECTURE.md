# TEKNOFEST production architecture

## Mission

```text
PARKUR1 (FCU AUTO mission)
  -> PARKUR2 (GUIDED destination; FCU BendyRuler steering)
  -> PARKUR2_FINISH_DETECTED
  -> HOLD_OR_SAFE_PAUSE
  -> PARKUR3_PRECHECK
  -> PARKUR3_SEARCH
  -> PARKUR3_ALIGN
  -> PARKUR3_ATTACK
  -> PARKUR3_REACQUIRE when required
  -> PARKUR3_TERMINAL_ATTACK
  -> PARKUR3_IMPACT_CONFIRMED
  -> DONE_HOLD
```

Production safety defaults remain closed: `enable_motion=false`,
`enable_setpoint_publish=false`, Parkur-3 guidance `command_allowed=false`, and
legacy `send_velocity=false`. The HSV guidance node has no MAVROS command or
mode interface. Only `mission_manager_node` owns `SetMode`.

## Parkur-3 motion adapter

```text
zed_hsv_node -> parkur3_guidance_node -> Parkur3GuidanceStatus
             -> parkur3_motion_adapter_node
             -> /mavros/setpoint_velocity/cmd_vel_unstamped (Twist)
```

The adapter is the only production Parkur-3 motion publisher. It performs only
gating, watchdog and clamping; search, terminal and impact decisions remain in
guidance. `linear.x` is forward m/s. `angular.z` uses ROS convention, positive
left/CCW, and is not inverted a second time.

`enable_motion` and `command_allowed` both default to `false`. Non-zero output
also requires MAVROS connected, confirmed `GUIDED`, matching motion-capable
mission/guidance states, fresh HSV guidance and finite proposals. After loss
of an active stream, three zero samples are sent before becoming silent. The
adapter owns no mode, arming, PWM or RC-override interface.

## Parkur 2

Parkur 2 is the TEKNOFEST fixed buoy/obstacle task. No moving-object tracker,
CPA or TCPA pipeline is used.

```text
ZED PointCloud2 -> ROI/voxel filter -> LaserScan
-> MAVROS obstacle plugin -> MAVLink OBSTACLE_DISTANCE
-> ArduRover proximity database -> BendyRuler -> FCU steering
```

The scan uses an explicit `task2_mavlink_body_frd` contract: forward is +X,
right is positive angle. A stale enabled cloud produces a close all-sector
barrier, not silence or a false clear direction. FCU parameters (`OA_TYPE`,
`PRX1_TYPE`, `AVOID_ENABLE`, `OA_DB_*`, `OA_BR_*`) are never written by this
software and require field configuration/verification.

## Parkur 3

Production detection is HSV-only. `zed_hsv_node` accepts the debounced Servo-8
RED/GREEN/BLACK target, locks it after mission start, and publishes `/hsv/*`.
There is no model, Ultralytics, TensorRT, ONNX, or YOLO inference dependency in
the production launch.

Camera yaw geometry is `atan2(target_center_x - cx, fx)`. A left target has a
negative camera bearing; proposed ROS yaw rate is positive (left/CCW). Search
never proposes forward motion. Attack retains continuous yaw correction.
Terminal blind commit is bounded. No groundspeed/IMU impact evidence is wired;
the current fallback requires a close visual/depth condition held for the
configured duration. This requires field validation.

## Race recording and CUAV logs

Primary onboard race visual deliverables are two 2 Hz MP4 files:

```text
~/teknofest_records/<run_id>/autonomy_camera.mp4
~/teknofest_records/<run_id>/obstacle_map.mp4
```

Callbacks use bounded non-blocking drop-oldest queues. Existing sessions are
never overwritten or deleted. The two primary files are
`autonomy_camera.mp4` and `obstacle_map.mp4`; no image is transported to ground.

Production CUAV telemetry CSV, blackbox telemetry and DataFlash download are
disabled. Obtain `.BIN` manually using Mission Planner/CUAV and run
`tools/export_teknofest_telemetry.py` locally. The converter never opens ROS,
MAVROS or a
serial device. `pymavlink` is an offline optional dependency.
