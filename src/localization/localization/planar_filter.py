"""Five-value planar EKF: x, y, yaw, turning speed, forward speed; rates in rad/s, speed in m/s, time in seconds."""
import math
import numpy as np


class PlanarFilter:
    def __init__(self, x=0., y=0., yaw=0.):
        self.state = np.array([x, y, yaw, 0., 0.], dtype=float)
        self.P = np.diag([.002**2, .002**2, .005**2, .02**2, .01**2])
        self.time = None

    @property
    def speed(self):
        return float(self.state[4])

    @speed.setter
    def speed(self, value):
        self.state[4] = value
        # A new independent encoder interval replaces the held input nuisance.
        self.P[4, :] = 0.
        self.P[:, 4] = 0.

    @property
    def speed_var(self):
        return float(self.P[4, 4])

    @speed_var.setter
    def speed_var(self, value):
        self.P[4, 4] = value

    def set_turning(self, rate, variance):
        """Take a turning speed as it is, without weighing it against anything."""
        self.state[3] = rate
        self.P[3, :] = 0.
        self.P[:, 3] = 0.
        self.P[3, 3] = variance

    def predict_to(self, stamp):
        if not math.isfinite(stamp):
            raise ValueError('timestamp must be finite')
        if self.time is None:
            self.time = stamp
            return True
        dt = stamp - self.time
        if dt < -1e-9 or dt > .5:
            return False
        if dt <= 0:
            return True
        x, y, yaw, omega = self.state[:4]
        a = yaw + .5 * omega * dt
        c, s = math.cos(a), math.sin(a)
        F = np.eye(5)
        F[0, 2], F[1, 2] = -self.speed*s*dt, self.speed*c*dt
        F[0, 3], F[1, 3], F[2, 3] = -.5*self.speed*s*dt*dt, .5*self.speed*c*dt*dt, dt
        F[0, 4], F[1, 4] = c*dt, s*dt
        # Held speed is a nuisance state, so gyro subdivision does not resample it.
        Q = np.diag([1e-7*dt, 1e-7*dt, 1e-6*dt, .09*dt, 0.])
        Q[2, 2] += .09*dt**3/3
        Q[2, 3] = Q[3, 2] = .09*dt**2/2
        self.state[:2] += self.speed*dt*np.array([c, s])
        self.state[2] = math.atan2(math.sin(yaw+omega*dt), math.cos(yaw+omega*dt))
        self.P = F@self.P@F.T + Q
        self.time = stamp
        return True

    def rate_update(self, rate, variance):
        if not math.isfinite(rate) or not math.isfinite(variance) or variance <= 0:
            raise ValueError('finite rate and positive variance required')
        H = np.array([0., 0., 0., 1., 0.])
        K = self.P@H / (self.P[3, 3]+variance)
        self.state += K*(rate-self.state[3])
        self.state[2] = math.atan2(math.sin(self.state[2]), math.cos(self.state[2]))
        A = np.eye(5)-np.outer(K, H)
        self.P = A@self.P@A.T + np.outer(K, K)*variance
        self.P = (self.P+self.P.T)*.5
