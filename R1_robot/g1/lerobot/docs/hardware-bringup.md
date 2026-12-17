# Deferred hardware bring-up

Physical actuation is not implemented or authorized by this repository. Before enabling it:

1. Fill in `deployment/hardware-inventory.yaml` with G1-23/G1-29, hand, camera, firmware and network details.
2. Verify the robot is physically supported, restrained/spotter-assisted, battery charged, and the hardware emergency stop is understood.
3. Validate DDS read-only state and camera streams with motors disabled.
4. Validate controller lifecycle and stopping behavior from the vendor/LeRobot controller contract. Never assume a last-command hold or power cut is safe for a balancing humanoid.
5. Test standing, stop and watchdog behavior manually before locomotion.
6. Only then add a hardware backend that requires a separate operator authorization and publishes through one authoritative command owner.

The existing wrapper at `../academy/sdk_wrapper.py` is an application-level Unitree SDK wrapper. It includes local CycloneDDS discovery, G1 joint maps, Dex3 and Inspire hand handling, and CRC fallback logic. It must be treated as a hardware integration dependency, not imported by simulation tests. Reconcile its 29-joint maps and hand calibration with the selected LeRobot embodiment before use.
