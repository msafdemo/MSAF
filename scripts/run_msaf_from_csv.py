import pandas as pd
import numpy as np
from collections import namedtuple
import pyproj

from kalman_filter import ExtendedKalmanFilter
from rotations import Quaternion
from plot_results import plot_trajectories

# Define the data structures for sensors
IMU = namedtuple('IMU', ['timestamp', 'accelerometer', 'gyroscope'])
Accelerometer = namedtuple('Accelerometer', ['x', 'y', 'z'])
Gyroscope = namedtuple('Gyroscope', ['x', 'y', 'z'])
GNSS = namedtuple('GNSS', ['timestamp', 'x', 'y', 'z'])

def lla_to_enu(lat, lon, alt, lat_ref, lon_ref, alt_ref):
    """
    Convert LLA to local ENU coordinates using pyproj.
    """
    # Define the coordinate systems
    lla = pyproj.CRS("EPSG:4326")  # WGS84 Geodetic
    ecef = pyproj.CRS("EPSG:4978") # ECEF

    # Create a transformer
    transformer = pyproj.Transformer.from_crs(lla, ecef, always_xy=True)

    # Convert reference point to ECEF
    x_ref, y_ref, z_ref = transformer.transform(lon_ref, lat_ref, alt_ref)

    # Convert current point to ECEF
    x, y, z = transformer.transform(lon, lat, alt)

    # Vector from reference to current point in ECEF
    vec = np.array([x - x_ref, y - y_ref, z - z_ref])

    # Rotation matrix to convert ECEF to ENU
    lon_ref_rad = np.radians(lon_ref)
    lat_ref_rad = np.radians(lat_ref)

    R = np.array([
        [-np.sin(lon_ref_rad), np.cos(lon_ref_rad), 0],
        [-np.sin(lat_ref_rad) * np.cos(lon_ref_rad), -np.sin(lat_ref_rad) * np.sin(lon_ref_rad), np.cos(lat_ref_rad)],
        [np.cos(lat_ref_rad) * np.cos(lon_ref_rad), np.cos(lat_ref_rad) * np.sin(lon_ref_rad), np.sin(lat_ref_rad)]
    ])

    # Rotate the vector
    enu = R @ vec
    return enu[0], enu[1], enu[2]


def main():
    # Load data
    imu_data = pd.read_csv('carla_data/imu.csv')
    gnss_data = pd.read_csv('carla_data/gnss.csv')

    # Set up the coordinate conversion
    lat_ref, lon_ref, alt_ref = gnss_data.iloc[0]['latitude'], gnss_data.iloc[0]['longitude'], gnss_data.iloc[0]['altitude']

    # Create a combined, sorted sensor stream
    sensor_stream = []

    for i, row in imu_data.iterrows():
        accel = Accelerometer(row['accel_x'], row['accel_y'], row['accel_z'])
        gyro = Gyroscope(row['gyro_x'], row['gyro_y'], row['gyro_z'])
        sensor_stream.append(('imu', IMU(row['timestamp'], accel, gyro)))

    for i, row in gnss_data.iterrows():
        x, y, z = lla_to_enu(row['latitude'], row['longitude'], row['altitude'], lat_ref, lon_ref, alt_ref)
        sensor_stream.append(('gnss', GNSS(row['timestamp'], x, y, z)))

    # Sort the stream by timestamp
    sensor_stream.sort(key=lambda x: x[1].timestamp)

    # Initialize the Kalman Filter
    ekf = ExtendedKalmanFilter()

    # Store results
    estimated_path = []
    true_path = []
    spoofed_path = []

    # Spoofing parameters
    spoofing_offset = np.array([30, -30, 0])
    spoofing_start_time = sensor_stream[len(gnss_data) + 2][1].timestamp # Start after a few measurements

    # Process the stream
    initialized = False
    gnss_init_count = 0
    init_samples = min(10, len(gnss_data) - 1)

    processed_imu = 0
    processed_gnss = 0

    for sensor_type, measurement in sensor_stream:
        if not initialized:
            if sensor_type == 'gnss' and gnss_init_count < init_samples:
                ekf.initialize_with_gnss(measurement, samples_to_use=init_samples)
                gnss_init_count += 1
            if gnss_init_count == init_samples:
                initialized = True
                ekf.last_ts = measurement.timestamp
                print("EKF Initialized")
            continue

        if sensor_type == 'imu':
            ekf.predict_state_with_imu(measurement)
            processed_imu += 1
        elif sensor_type == 'gnss':
            true_pos = np.array([measurement.x, measurement.y, measurement.z])
            true_path.append(true_pos)

            spoofed_pos = true_pos
            if measurement.timestamp >= spoofing_start_time:
                spoofed_pos = true_pos + spoofing_offset

            spoofed_path.append(spoofed_pos)

            spoofed_measurement = GNSS(measurement.timestamp, spoofed_pos[0], spoofed_pos[1], spoofed_pos[2])

            ekf.correct_state_with_gnss(spoofed_measurement)
            estimated_path.append(ekf.get_location())
            processed_gnss += 1

    print(f"Processed {processed_imu} IMU readings after initialization.")
    print(f"Processed {processed_gnss} GNSS readings for correction.")
    print("Finished processing data.")

    print("True Path (last 5):", true_path[-5:])
    print("Spoofed Path (last 5):", spoofed_path[-5:])
    print("Estimated Path (last 5):", estimated_path[-5:])

    # Plot the results
    if true_path and estimated_path and spoofed_path:
        plot_trajectories(true_path, estimated_path, spoofed_path)

if __name__ == '__main__':
    main()
