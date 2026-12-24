
import numpy as np


class DifferentialDrive:
    def __init__(self, wheel_radius, wheel_base):
        """
        Parameters:
            wheel_radius: Wheel radius (m)
            wheel_base: Distance between wheels (m)
        """
        self.r = wheel_radius
        self.L = wheel_base

    def forward_kinematics(self, omega_left, omega_right, theta):
        """
        Wheel odometry -> Global robot velocity.

        Parameters:
            omega_left: Left wheel angular velocity (rad/s)
            omega_right: Right wheel angular velocity (rad/s)
            theta: Robot heading in global frame (rad)

        Returns:
            vx: Global X velocity (m/s)
            vy: Global Y velocity (m/s)
            omega: Robot angular velocity (rad/s)
        """

        # Robot velocity in local frame
        v = (self.r / 2) * (omega_right + omega_left)

        omega = (self.r / self.L) * (omega_right - omega_left)

        # Transform linear velocity to global frame
        vx = v * np.cos(theta)
        vy = v * np.sin(theta)

        return vx, vy, omega

    def inverse_kinematics(self, vx, vy, omega, theta):
        """
        Global robot velocity -> Wheel angular velocities.

        Parameters:
            vx: Desired global X velocity (m/s)
            vy: Desired global Y velocity (m/s)
            omega: Desired angular velocity (rad/s)
            theta: Robot heading in global frame (rad)

        Returns:
            omega_left: Left wheel angular velocity (rad/s)
            omega_right: Right wheel angular velocity (rad/s)
        """

        # Transform global velocity to robot local frame
        v = vx * np.cos(theta) + vy * np.sin(theta)

        # Check nonholonomic constraint
        lateral_velocity = -vx * np.sin(theta) + vy * np.cos(theta)

        if not np.isclose(lateral_velocity, 0.0, atol=1e-6):
            raise ValueError(
                "Differential drive cannot achieve lateral velocity."
            )

        # Inverse differential-drive kinematics
        omega_right = (v + (self.L / 2) * omega) / self.r
        omega_left = (v - (self.L / 2) * omega) / self.r

        return omega_left, omega_right


if __name__ == "__main__":
    # Example usage
    robot = DifferentialDrive(
    wheel_radius=0.1,  # 10 cm
    wheel_base=0.30     # 30 cm
    )

    # Example 1: Forward kinematics
    # Both wheels moving at 10 rad/s
    theta = np.deg2rad(45)

    vx, vy, omega = robot.forward_kinematics(
        omega_left=5,
        omega_right=10,
        theta=theta
    )

    print("Global velocity:")
    print(f"Vx: {vx:.3f} m/s")
    print(f"Vy: {vy:.3f} m/s")
    print(f"Angular velocity: {omega:.3f} rad/s")


    # Example 2: Inverse kinematics
    # Desired global velocity along the robot heading
    v = 0.5

    vx_desired = v * np.cos(theta)
    vy_desired = v * np.sin(theta)
    omega_desired = 0

    omega_left, omega_right = robot.inverse_kinematics(
        vx_desired,
        vy_desired,
        omega_desired,
        theta
    )

    print("\nRequired wheel velocities:")
    print(f"Left: {omega_left:.3f} rad/s")
    print(f"Right: {omega_right:.3f} rad/s")