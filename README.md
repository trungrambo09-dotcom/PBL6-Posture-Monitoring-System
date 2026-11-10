# PBL6 – Wearable Posture Monitoring System
ESP32 DevKit V1 + TCA9548A + 6 MPU6050-compatible IMUs

## Included source files

| File | Source | Purpose / related test |
|---|---|---|
| `01_MPU6050_Calibration_6Faces_ORIGINAL.ino` | Original uploaded `.ino` | Manual six-face accelerometer calibration |
| `02_MPU6050_6Face_AutoCalibration_ORIGINAL.ino` | Original uploaded `.ino` | Automatic six-face calibration and NVS storage |
| `03_Six_MPU_Calibrated_Reading_Auto_Gyro_Offset_FROM_WORD.ino` | `bản hiệu chuẩn 1.docx` | Read six IMUs using accelerometer Bias/Scale; calculate gyro offset; print roll/pitch |
| `04_PM_IT_03_Sensor_Sampling_Rate_FROM_WORD.ino` | `hiệu chuẩn 2.docx` | PM-IT-03 sampling-rate / Wi-Fi telemetry benchmark |
| `05_PM_IT_04_One_Touch_Posture_Calibration_FROM_WORD.ino` | `bản test 4.docx` | PM-IT-04 one-button neutral-posture calibration, GPIO27, NVS |
| `06_PM_IT_05_Angle_Accuracy_Test_FROM_WORD.ino` | `bản test 3.docx` | PM-IT-05 static angle accuracy at -30, 0, +20, +60, +90 degrees |
| `07_PBL6_Integrated_Firmware_Dashboard_FROM_CHAT.ino` | Pasted source text in conversation | Integrated six-IMU firmware, risk logic, filtering and SoftAP dashboard |

`07_Test_Logs/PM_IT_06_Forward_Bending_Test_Log.txt` is a Serial Monitor log, not an Arduino sketch.

## Test evidence summarized in the archived project notes

- PM-IT-03: 300 s run, 6000/6000 complete sensor sets, approximately 20 Hz, zero reported I2C/read errors, 299 HTTP telemetry requests.
- PM-IT-04: one-button calibration reported 1118 ms; six relative angles within ±2 degrees; NVS save and restore reported OK.
- PM-IT-05: five reference angles; 30/30 sensor measurements passed the ±5 degree criterion; maximum reported error 1.33 degrees.
- PM-IT-06: bench log shows Acceptable near 18 degrees, Warning above 20 degrees with alert after 4 seconds, and Critical above 60 degrees with immediate software alert. The log is a bench test using MPU1; it does not prove physical vibration.
- PM-IT-07: EMA / hysteresis / timer-reset behavior was summarized in archived bench notes. Do not claim every formal test step passed without its matching evidence.
- Dashboard: screenshots and notes show six angle values, color states and Offline display. This does not complete every formal integration step.

## Provenance and verification status

- The four `.ino` files extracted from Word preserve paragraph order. Word non-breaking spaces were normalized to ordinary spaces. They have **not** been recompiled or retested as part of this packaging step.
- The two six-face calibration `.ino` files are copied from the original uploaded source files.
- The integrated firmware is copied from the 893-line text source in the conversation.
- An archived source appendix explicitly labels some standalone PM-IT-03/04/05/06/07/10 sketches as reconstructed because the exact original standalone files were not available. Those reconstructed versions must not be represented as the exact code used for original PASS evidence unless compared with the original logs and retested.
- PM-IT-01, IT-01, IT-02, ST-02 and AT-01 remain partially verified or not run according to the archived test summary. Flat-plate testing does not establish full wearable accuracy; software `ALERT ON` does not prove that a vibration motor physically operated.

## Hardware assumptions found in the source

- ESP32 DevKit V1
- SDA GPIO21, SCL GPIO22
- TCA9548A address `0x70`
- MPU address `0x68`, one sensor per TCA channel
- GPIO27 posture-calibration button, `INPUT_PULLUP`
- Serial Monitor: 115200 baud
- I2C: 100 kHz

Upload one standalone `.ino` at a time. Check the actual board wiring, power and sensor pinout before testing.
