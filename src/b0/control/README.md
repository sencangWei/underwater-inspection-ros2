# control

控制核心：pilot、station hold、approach guard、推进器分配接口和运动安全合同。只依赖 `contracts`（本层为纯 Python/NumPy，不依赖 ROS/仿真/adapters）。

## 已迁移

- `station_hold.py`：`StationHold`、`StationHoldConfig`、`HoldCommand`、`JoystickSample`/`PoseSample`/`VelocitySample`、`horizontal_brake_force`、`brake_force_with_near_zero_guard`、`reset_velocity_integrators`；
- `horizontal_dob.py`：`HorizontalDOB`、`HorizontalDOBConfig`、`HorizontalMotion`、`AppliedThrustInterval`、`DisturbanceObservation`；
- `approach_speed_guard.py`：`approach_speed_limit`（approach 速度上限，非速度指令）；
- `rolling_motion.py`：低速零流运动限制与 `world_xy`/`admissible_motion`/`stopping_m`/`velocity_wrench`。

## 迁移备注

- 旧路径 `stage4/{station_hold,horizontal_dob,approach_speed_guard,rolling_motion}.py` 保留薄兼容层；
- pilot（`stage3/live_opti_acoustic_survey_reference.py`）、推进器通用分配（`stage3/run_b0_live_opti_acoustic.py` 等）仍在 `stage3` 待迁；`real_b0` 硬件 adapter 未实现。
- 验证：`tests/b0/test_control_core.py`、`stage4/tests/test_station_hold.py`、`test_horizontal_dob.py`、`test_approach_speed_guard.py`、`test_t5_applied_dob.py`、`test_run_b0_hold_smoke.py`。
