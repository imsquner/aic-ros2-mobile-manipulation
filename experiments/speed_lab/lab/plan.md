# Speed8 experiment plan

Approved 2026-10-25: isolated desktop copy; original Source and provincial submission untouched; no real key copies or paid API.

Goal: actual 7.6 m/s for >=1 simulated second, 3 controlled acceleration/stop runs, then fastest viable competition profile using paired fixed 10-task baseline/candidate tests. If unreachable, prove limits and retain highest passed speed.

Protocol: current,1.5,2,3,4,6,8 m/s; gate each level on straight/stop, turn and existing passage. Preserve world2, points/maps/frozen matrices, physical model, collision monitor and low-speed grasp. Record /clock, model states, odometry, velocity chain, contact evidence and wall real-time factor. Stop level on collision, instability, cargo drop, stale sensing, insufficient braking space or safety-chain failure. Never claim passed from parameter or spike.

Stages: [ ] integrity/environment [ ] focused checks/build [ ] complete READY [ ] baseline [ ] speed ladder [ ] loaded/dynamic [ ] paired task comparison [ ] final verification/cleanup.

Authoritative experimental source: desktop AIC_SpeedLab git codex/speed8; deploy exact commits to VM /home/ros/Desktop/AIC_SpeedLab. Existing VM source and dirty matrices remain untouched. All test logs/checkpoints in lab; Work root receives links to run evidence. ASCII physical path avoids known ROSIDL build error.

Unknowns: current baseline runtime acceptance, availability of sufficiently long free path, effective deceleration, live API-free task injection. No completion ETA until smoke test measures runtime.
