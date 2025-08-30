import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import numpy as np

def plot_trajectories(true_path, estimated_path, spoofed_path, output_filename='trajectory_plot.png'):
    """
    Generates a 3D plot of the true, estimated, and spoofed vehicle trajectories.

    :param true_path: List of [x, y, z] points for the true path.
    :param estimated_path: List of [x, y, z] points for the estimated path.
    :param spoofed_path: List of [x, y, z] points for the spoofed path.
    :param output_filename: The name of the file to save the plot to.
    """
    fig = plt.figure(figsize=(10, 8))
    ax = fig.add_subplot(111, projection='3d')

    # Convert paths to numpy arrays for easier indexing
    true_path = np.array(true_path)
    estimated_path = np.array(estimated_path)
    spoofed_path = np.array(spoofed_path)

    # Plot the paths
    if len(true_path) > 0:
        ax.plot(true_path[:, 0], true_path[:, 1], true_path[:, 2], color='g', label='True Path')
    if len(spoofed_path) > 0:
        ax.plot(spoofed_path[:, 0], spoofed_path[:, 1], spoofed_path[:, 2], color='r', linestyle='--', label='Spoofed GNSS')
    if len(estimated_path) > 0:
        ax.plot(estimated_path[:, 0], estimated_path[:, 1], estimated_path[:, 2], color='b', label='Estimated Path')

    # Set labels and title
    ax.set_xlabel('East (m)')
    ax.set_ylabel('North (m)')
    ax.set_zlabel('Up (m)')
    ax.set_title('Vehicle Trajectory')
    ax.legend()
    ax.grid(True)

    # Save the plot
    plt.savefig(output_filename)
    print(f"Plot saved to {output_filename}")
    plt.close(fig)
