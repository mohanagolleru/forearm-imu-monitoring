# Forearm IMU Monitoring

Code for a forearm-worn sensor that records arm turning speed during a seated phone-transfer task (SSIE 639 final project).

<p align="center">
  <img src="images/sensor-worn.jpg" width="380" alt="GY-521 sensor strapped to the forearm and wired to the Arduino">
</p>

<p align="center">
  <img src="images/dashboard.jpg" width="760" alt="Serial Studio trial recorder during a recording">
</p>

## Hardware

- ELEGOO Uno R3
- GY-521 (MPU-6050)
- Wiring: VCC → 5V, GND → GND, SCL → A5, SDA → A4

## Run

1. Upload `firmware/forearm_imu_logger/forearm_imu_logger.ino` with the Arduino IDE. Keep the sensor still for 2 s at power-up while the gyroscope calibrates.
2. Open `serial-studio/forearm_trials.ssproj` in Serial Studio Pro, connect to the Uno at 250000 baud, and use the Trial recorder to start and finish each trial. Each trial is saved as one CSV file.
3. Run the analysis on the folder of trial CSV files:

```bash
pip install -r analysis/requirements.txt
python analysis/analyze_trials.py path/to/csv_folder
```

The script prints the recording checks and summary statistics and saves `figure_5.png`.
