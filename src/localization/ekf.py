"""Wheel/gyro EKF with gyro bias, per-beacon RSSI offsets and robust scalar updates.

State is [x, y, yaw, gyro_bias, offset_1 ... offset_B]. Offsets are in dBm and
absorb calibration error or blockage that the fitted path-loss model cannot explain.
"""
import numpy as np
from .models import motion, rssi_model, wrap

POSE = 4  # x, y, yaw, gyro bias; beacon offsets follow in configured order.


class LocalizationEKF:
    def __init__(self, config, calibration, use_imu=True, bias0=0.):
        self.c, self.calibration, self.use_imu = config, calibration, use_imu
        self.beacons = {b['id']: b['xyz'] for b in config['beacons']}
        self.offset_index = {identity: POSE+i for i, identity in enumerate(self.beacons)}
        self.x = np.r_[config['start'], bias0, np.zeros(len(self.beacons))].astype(float)
        offset_variance = config['filter']['offset_sigma_db']**2
        self.P = np.diag([.25**2, .25**2, .08**2, .008**2 if use_imu else 1e-12,
                          *[offset_variance]*len(self.beacons)])
        self.outlier_streak = dict.fromkeys(self.beacons, 0)
        self.diagnostics = []

    def predict(self, dt, speed, gyro, slipping=False):
        if not self.use_imu:
            self.x[3] = 0
        f = self.c['filter']
        self.x[:POSE], F_pose, G = motion(self.x[:POSE], speed, gyro, dt)
        F = np.eye(len(self.x)); F[:POSE, :POSE] = F_pose
        # Input sample-average variance = continuous white-noise intensity / dt.
        speed_sigma = f['slip_speed_sigma_mps_sqrt_s' if slipping else 'speed_sigma_mps_sqrt_s']
        W = np.diag([speed_sigma**2, f['gyro_sigma_rad_sqrt_s']**2])/dt
        Q = np.diag([0, 0, 0, f['bias_walk_radps_sqrt_s']**2*dt if self.use_imu else 0,
                     *[f['offset_walk_db_sqrt_s']**2*dt]*len(self.beacons)])
        Q[:POSE, :POSE] += G@W@G.T
        self.P = F@self.P@F.T + Q
        self.P = (self.P+self.P.T)/2

    def pose_covariance(self):
        return self.P[:POSE, :POSE].copy()

    def offsets(self):
        return {identity: float(self.x[j]) for identity, j in self.offset_index.items()}

    def hold(self, dt):
        """Keep the pose on stale controls and grow uncertainty rather than invent motion."""
        self.P[range(POSE), range(POSE)] += np.array([.5, .5, .1, .001])*dt

    def update(self, identity, measured, t=0.):
        diag = {'t':float(t), 'beacon_id':identity, 'accepted':False}
        if identity not in self.beacons or identity not in self.calibration['beacons'] or not np.isfinite(measured):
            diag['reason'] = 'unknown_or_invalid'; self.diagnostics.append(diag); return False
        cal = self.calibration['beacons'][identity]
        xyz = self.beacons[identity]
        distance = np.sqrt(np.sum((self.x[:2]-xyz[:2])**2)+(self.c['receiver_z_m']-xyz[2])**2)
        if not cal['min_distance_m'] <= distance <= cal['max_distance_m']:
            diag['reason'] = 'model_domain'; self.diagnostics.append(diag); return False
        f = self.c['filter']
        j = self.offset_index[identity]
        predicted, H_pose = rssi_model(self.x[:POSE], xyz, self.c['receiver_z_m'], cal['p0_dbm'], cal['n'])
        H = np.zeros(len(self.x)); H[:POSE] = H_pose; H[j] = 1
        R = cal['variance_dbm2']
        innovation = measured-predicted-self.x[j]
        S = float(H@self.P@H+R)
        nis = float(innovation**2/S)
        normalized = innovation/np.sqrt(S)
        diag.update(innovation_dbm=float(innovation), nis=nis, innovation_variance_dbm2=S)
        self.track_outliers(identity, normalized)
        if nis > f['nis_gate']:
            diag['reason'] = 'nis_gate'; self.diagnostics.append(diag); return False
        # Huber weight: residuals beyond the threshold get proportionally less trust.
        R *= max(1., abs(normalized)/f['huber_sigma'])
        S = float(H@self.P@H+R)
        K = self.P@H/S
        self.x += K*innovation; self.x[2] = wrap(self.x[2])
        A = np.eye(len(self.x))-np.outer(K,H)
        self.P = A@self.P@A.T + np.outer(K,K)*R
        self.P = (self.P+self.P.T)/2
        diag.update(accepted=True, reason='accepted'); self.diagnostics.append(diag)
        return True

    def track_outliers(self, identity, normalized):
        """Re-open a beacon's offset after a run of same-sign outliers (a signal step)."""
        f = self.c['filter']; streak = self.outlier_streak[identity]
        if abs(normalized) <= f['huber_sigma']:
            streak = 0
        else:
            sign = 1 if normalized > 0 else -1
            streak = streak+sign if streak*sign > 0 else sign
        if abs(streak) >= f['offset_reopen_count']:
            j = self.offset_index[identity]
            self.P[j, j] += f['offset_sigma_db']**2
            streak = 0
        self.outlier_streak[identity] = streak
