"""Global pose search for a wrong start: particle filter, then hand-over to the EKF.

Each particle carries a pose plus a Gaussian offset per beacon (Rao-Blackwellized),
so a miscalibrated radio does not prevent the search from finding the robot.
A search starts when the EKF's recent NIS is too high. It replaces the EKF pose only
after converging elsewhere AND predicting the same recent packets clearly better.
"""
from collections import deque
import numpy as np
from .ekf import POSE
from .models import wrap


class ParticleSearch:
    def __init__(self, config, calibration, rng, bias):
        r = config['recovery']; n = int(r['particles'])
        self.c, self.cal, self.rng, self.bias = config, calibration, rng, bias
        xmin, xmax, ymin, ymax = r['bounds_m']
        self.pose = np.column_stack([rng.uniform(xmin, xmax, n), rng.uniform(ymin, ymax, n),
                                     rng.uniform(-np.pi, np.pi, n)])
        self.beacons = {b['id']: (i, np.array(b['xyz'])) for i, b in enumerate(config['beacons'])}
        self.offset = np.zeros((n, len(self.beacons)))
        # Given a pose, offset variance does not depend on the measured value, so all particles share it.
        self.offset_variance = np.full(len(self.beacons), config['filter']['offset_sigma_db']**2)
        self.weight = np.full(n, 1/n)

    def predict(self, dt, speed, gyro, slipping):
        f = self.c['filter']; n = len(self.pose)
        speed_sigma = f['slip_speed_sigma_mps_sqrt_s' if slipping else 'speed_sigma_mps_sqrt_s']
        distance = speed*dt+self.rng.normal(0, speed_sigma*np.sqrt(dt), n)
        turn = (gyro-self.bias)*dt+self.rng.normal(0, f['gyro_sigma_rad_sqrt_s']*np.sqrt(dt), n)
        mid = self.pose[:, 2]+turn/2
        self.pose[:, 0] += distance*np.cos(mid); self.pose[:, 1] += distance*np.sin(mid)
        self.pose[:, 2] = wrap(self.pose[:, 2]+turn)
        self.offset_variance += f['offset_walk_db_sqrt_s']**2*dt

    def update(self, identity, measured):
        """Weight particles; return the packet's log predictive density and expected NIS."""
        i, xyz = self.beacons[identity]; p = self.cal['beacons'][identity]
        distance = np.sqrt(np.sum((self.pose[:, :2]-xyz[:2])**2, axis=1)+(self.c['receiver_z_m']-xyz[2])**2)
        innovation = measured-p['p0_dbm']+10*p['n']*np.log10(distance)-self.offset[:, i]
        R = p['variance_dbm2']; S = self.offset_variance[i]+R
        nis = innovation**2/S; expected_nis = float(self.weight@nis)
        log_likelihood = packet_score(nis, S, self.c)
        peak = log_likelihood.max()
        self.weight *= np.exp(log_likelihood-peak)
        total = self.weight.sum(); self.weight /= total
        gain = self.offset_variance[i]/S
        self.offset[:, i] += gain*innovation; self.offset_variance[i] *= 1-gain
        if 1/np.sum(self.weight**2) < len(self.weight)/2:
            self.resample()
        return float(peak+np.log(total)), expected_nis

    def resample(self):
        n = len(self.weight)
        picks = np.searchsorted(np.cumsum(self.weight), (self.rng.random()+np.arange(n))/n)
        picks = np.minimum(picks, n-1)
        self.pose, self.offset = self.pose[picks], self.offset[picks]
        self.weight = np.full(n, 1/n)

    def estimate(self):
        """Weighted mean and covariance of [x, y, yaw, offsets]."""
        yaw = np.arctan2(self.weight@np.sin(self.pose[:, 2]), self.weight@np.cos(self.pose[:, 2]))
        mean = np.r_[self.weight@self.pose[:, :2], yaw, self.weight@self.offset]
        error = np.column_stack([self.pose, self.offset])-mean; error[:, 2] = wrap(error[:, 2])
        cov = (error*self.weight[:, None]).T@error
        cov[range(3, len(cov)), range(3, len(cov))] += self.offset_variance
        return mean, cov


def packet_score(nis, variance, config):
    """Gaussian log density without its constant; capped so one outlier cannot decide."""
    return -.5*(np.minimum(nis, config['filter']['nis_gate'])+np.log(variance))


class Recovery:
    def __init__(self, config, calibration, bias0):
        self.c, self.cal, self.bias0 = config, calibration, bias0
        self.rng = np.random.default_rng(0)  # Fixed seed keeps replay exact.
        self.search = None; self.started = None
        self.nis = deque(); self.evidence = deque(); self.handovers = []; self.searches = 0

    def predict(self, dt, speed, gyro, slipping):
        if self.search is not None:
            self.search.predict(dt, speed, gyro, slipping)

    def update(self, ekf, identity, measured, t):
        """Call after ekf.update() for the same packet. Returns True on hand-over."""
        diag = ekf.diagnostics[-1]; r = self.c['recovery']; gate = self.c['filter']['nis_gate']
        # A packet outside the model domain counts as a full outlier at the EKF's pose.
        nis = min(diag.get('nis', gate), gate)
        variance = diag.get('innovation_variance_dbm2', self.cal['beacons'][identity]['variance_dbm2'])
        self.nis.append((t, nis))
        self.trim(self.nis, t)
        if self.search is None:
            full = t-self.nis[0][0] > .8*r['window_s']
            if full and np.mean([v for _, v in self.nis]) > r['nis_trigger']:
                self.search = ParticleSearch(self.c, self.cal, self.rng, self.bias0)
                self.started = t; self.evidence.clear(); self.searches += 1
            return False
        score, search_nis = self.search.update(identity, measured)
        mean, cov = self.search.estimate()
        converged = np.sqrt(np.trace(cov[:2, :2])) < r['converged_position_m'] and np.sqrt(cov[2, 2]) < r['converged_yaw_rad']
        if not converged:
            self.evidence.clear()
        else:
            self.evidence.append((t, score-packet_score(nis, variance, self.c), search_nis))
            self.trim(self.evidence, t)
            if t-self.evidence[0][0] > .8*r['window_s']:
                differs = (np.linalg.norm(mean[:2]-ekf.x[:2]) > r['converged_position_m']
                           or abs(wrap(mean[2]-ekf.x[2])) > r['converged_yaw_rad'])
                if not differs:
                    self.stop()
                elif (sum(v for _, v, _ in self.evidence) > r['evidence_margin']
                      and np.mean([v for _, _, v in self.evidence]) < r['nis_trigger']):
                    # If the search also fits badly, the noise model is wrong, not the pose.
                    self.hand_over(ekf, mean, cov, t)
                    return True
        if self.search is not None and t-self.started > r['timeout_s']:
            self.stop()
        return False

    def trim(self, window, t):
        while t-window[0][0] > self.c['recovery']['window_s']:
            window.popleft()

    def stop(self):
        self.search = None; self.nis.clear(); self.evidence.clear()

    def hand_over(self, ekf, mean, cov, t):
        keep = [0, 1, 2, *range(POSE, len(ekf.x))]
        ekf.x[keep] = mean; ekf.x[3] = self.bias0
        ekf.P[:] = 0; ekf.P[np.ix_(keep, keep)] = cov; ekf.P[3, 3] = .008**2
        ekf.outlier_streak = dict.fromkeys(ekf.outlier_streak, 0)
        self.handovers.append(float(t)); self.stop()
