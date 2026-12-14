#  IMU Correction Code

This project contains MATLAB and Python implementations of the IMU correction procedures and algorithms presented in:

[citation here]
Foulger LH & Charlton JM. The errors lurking within: a tutorial on IMU signal correction for motion capture.

## Project Structure

**MATLAB Code/**: MATLAB implementations of IMU correction code
   - `IMU.m`: class for storing IMU data and correction parameters
   - `correctAcc.m`: Function to apply accelerometer correction parameters to the linear acceleration data in an imu object
   - `correctGyr.m`: Function to apply gyroscope correction parameters to the angular velocity data in an imu object 
   - `correctMag.m`: Function to apply magnetometer correction parameters to the magnetic field strength data in an imu object 
   - `correctSensor_LS.m`: Helper function to apply correction parameters (from least squares approach) to sensor data
   - `correctSensor.m`: Helper function to apply correction parameters (from SVD approach) to sensor data
   - `createAccCorrection.m`: Function to create the accelerometer correction parameters
   - `createCorrectionMatrices.m`: Helper function to apply the SVD approach to estimate scaling and misalignment matrices
   - `createGyrCorrection.m`: Function to create the gyroscope correction parameters
   - `createMagCorrection.m`: Function to create the magnetometer correction parameters
- **src/imucal/**: Python package containing the IMU correction code
   - `imu.py`: `IMU` class for storing IMU data and correction parameters
   - `acceleration.py`: Accelerometer calibration and correction functions (create_acc_correction & correct_acc)
   - `gyroscope.py`: Gyroscope calibration and correction functions (create_gyr_correction & correct_gyr)
   - `magnetometer.py`: Magnetometer calibration and correction functions (create_mag_correction & correct_mag)
   - `helpers.py`: Utility functions for correction matrix calculations (create_correction_matrices, correct_sensor, & correct_sensor_ls)
- **Sample Data/**: The sample data from the two IMUs
- `src/imucal/__init__.py`: Package exports and initialization
- **IMUCorrection_Interactive.ipynb**: Jupyter notebook with interactive demonstrations
- **IMUCorrection_Interactive.m**: MATLAB live script with interactive demonstrations
- **walkingValidation.m**: MATLAB script to run validation of IMU correction protocols via short walk trial (see below for more details)

## To run in MATLAB

The MATLAB files were created using MATLAB 2026a. Backwards compatibility may not be guaranteed. The following MATLAB add-ons are required:
- Signal Processing Toolbox

## To run in Python 

This project's environment is controlled using `uv`. 

Install the package and dependencies using [uv](https://docs.astral.sh/uv/):

```bash
uv sync
```

This installs the package and all dependencies defined in `pyproject.toml`. For Jupyter support, the notebook dependencies are already included.

# Walking validation of IMU calibration

MATLAB script (`walkingValidation.m`) that validates an IMU calibration protocol
(6-pose accelerometer correction + gyroscope bias) against optical motion capture
in a short walking trial. For a foot or shank IMU with a 3-marker cluster it compares
(1) pitch from a complementary filter (raw vs corrected IMU) with cluster pitch, and
(2) net linear acceleration (incl. gravity) with the double-differentiated cluster centroid.

**Data (in `Sample Data/`):**
- `shortWalk.txt`: columns `time`, `<sensor>1x … 3z` (markers, mm, Y-up lab frame),
  `<sensor>_ax … _gz` (accel m/s², gyro deg/s), where `<sensor>` is `foot` or `shank`.

**Run:**
1. Open `walkingValidation.m`, set `sensor = "shank"` or `"foot"`.
2. Run the script (F5). It produces one figure: pitch (raw vs corrected IMU vs mocap)
   and net acceleration, with RMSE in the legends.

**Conventions:** IMU frame x-forward, y-right, z-down (ZYX Euler angles). Both systems are
levelled to zero pitch/roll over the start window, and the mocap is shifted by the estimated lag.




