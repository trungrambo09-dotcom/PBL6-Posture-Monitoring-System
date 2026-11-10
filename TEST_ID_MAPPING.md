# PBL6 source-to-test mapping

| Test ID | Code / evidence | Notes |
|---|---|---|
| ST-01 | Integrated firmware + boot logs | Startup evidence is partial; verify all required power-cycle and hardware conditions separately. |
| UT-01 | Calibrated sensor reading + six-face calibration sketches | Six sensors were detected/read; check WHO_AM_I notes because observed module IDs were not identical. |
| UT-02 | `04_PM_IT_03_Sensor_Sampling_Rate_FROM_WORD.ino` | Test summary reports 20 Hz / 300 s / 6000 complete sets. Confirm this Word source version matches the exact sketch used for the original run. |
| UT-03 | `05_PM_IT_04_One_Touch_Posture_Calibration_FROM_WORD.ino` | Test summary reports 1118 ms, 6/6 within ±2 degrees, NVS save/restore. |
| UT-04 | `06_PM_IT_05_Angle_Accuracy_Test_FROM_WORD.ino` | Test summary reports 30/30 and maximum error 1.33 degrees. |
| UT-05 | Integrated firmware risk logic + PM-IT-06 log | Bench evidence only; MPU1 on plate. |
| UT-06 | Integrated firmware filtering / hysteresis + archived bench notes | Do not mark every formal test step PASS without matching evidence. |
| IT-01 | No complete verified sketch identified | Lateral tilt / torso twist needs body-relative algorithm and validation. |
| IT-02 | No verified physical motor-latency code/evidence identified | Requires motor driver and physical latency measurement. |
| IT-03 | Integrated firmware dashboard | UI is shown in screenshots; formal integration test remains partial / Not run in the latest table. |
| ST-02 | No battery-runtime sketch/evidence identified | Battery and 8-hour runtime test pending. |
| AT-01 | No code required | Weigh the completed wearable, finalize BOM and evaluate comfort. |
