"""Grip-anchored TCP targets, independent of input rate and IK progress.

Quaternions use scipy's xyzw convention. Times are monotonic seconds from one
clock. Call update only for new samples, target on every control tick. Deadbands
are spatial tolerances (metres/radians), never per-frame motion thresholds.
"""
import numpy as np
from scipy.spatial.transform import Rotation


def _finite(value, shape, name):
    a = np.asarray(value, dtype=float)
    if a.shape != shape or not np.all(np.isfinite(a)):
        raise ValueError(f"{name} must be finite with shape {shape}")
    return a.copy()


def _orthogonal(value, name, proper=False):
    a = _finite(value, (3, 3), name)
    if not np.allclose(a.T @ a, np.eye(3), atol=1e-7, rtol=0):
        raise ValueError(f"{name} must be orthogonal")
    if proper and not np.isclose(np.linalg.det(a), 1., atol=1e-7):
        raise ValueError(f"{name} must be a proper SO(3) rotation")
    return a


def _hand(pos, quat):
    p = _finite(pos, (3,), "hand_pos")
    q = _finite(quat, (4,), "hand_quat")
    norm = np.linalg.norm(q)
    if not np.isfinite(norm) or norm < 1e-12:
        raise ValueError("hand_quat must have nonzero finite norm")
    return p, Rotation.from_quat(q / norm).as_matrix()


def _time(now):
    now = float(now)
    if not np.isfinite(now):
        raise ValueError("time must be finite")
    return now


class AnchoredPoseTarget:
    # Speed thresholds in mapped robot TCP space (m/s and rad/s):
    # low speed / tremors keep the base `smooth_alpha` (0.35 -> 38.7 ms group delay)
    # to smooth wireless VR bursts, while intentional fast swings smoothly widen
    # filter bandwidth up to `FAST_ALPHA_CAP` (~13 ms group delay) with zero overshoot.
    FAST_LIN_LOW = 0.25
    FAST_LIN_HIGH = 0.85
    FAST_ANG_LOW = 2.5
    FAST_ANG_HIGH = 6.0
    FAST_SPEED_TAU = 0.045
    FAST_OMEGA_GAIN = 3.0
    FAST_ALPHA_CAP = 0.72

    def __init__(self, tuning, translation_remap, axis_remap, rotation_signs,
                 control_frame="tool"):
        if control_frame not in ("tool", "base_link"):
            raise ValueError("control_frame must be tool or base_link")
        self.control_frame = control_frame
        self.translation = _finite(translation_remap, (3, 3), "translation_remap").T
        axis = _orthogonal(axis_remap, "axis_remap")
        signs = _finite(rotation_signs, (3,), "rotation_signs")
        sign_rotation = _orthogonal(np.diag(signs), "rotation_signs", proper=True)
        # Conjugation, unlike component-wise Euler changes, preserves composition
        # and stays continuous when the relative hand rotation crosses 180 degrees.
        basis = (axis.T if control_frame == "tool" else
                 _orthogonal(self.translation, "base_link translation_remap"))
        self.rotation_map = sign_rotation @ basis
        self.alpha = float(tuning.smooth_alpha)
        if not np.isfinite(self.alpha) or not 0 < self.alpha <= 1:
            raise ValueError("smooth_alpha must be in (0, 1]")
        if self.alpha == 1.:
            self._omega_base = 0.
            self._omega_fast = 0.
        else:
            self._omega_base = float(-120. * np.log1p(-self.alpha))
            omega_cap = float(-120. * np.log1p(-self.FAST_ALPHA_CAP))
            self._omega_fast = max(
                self._omega_base,
                min(self._omega_base * self.FAST_OMEGA_GAIN, omega_cap),
            )
        self._omega = self._omega_base
        self._speed_lin = 0.
        self._speed_ang = 0.
        self.t_in, self.t_out, self.r_in, self.r_out = [
            float(getattr(tuning, key)) for key in
            ("deadband_t_in", "deadband_t_out", "deadband_r_in", "deadband_r_out")]
        if (not np.all(np.isfinite([self.t_in, self.t_out, self.r_in, self.r_out]))
                or not 0 <= self.t_in <= self.t_out
                or not 0 <= self.r_in <= self.r_out):
            raise ValueError("deadband thresholds must satisfy 0 <= in <= out")
        rest_frames = getattr(tuning, "rest_confirm_frames", 3)
        if (isinstance(rest_frames, bool)
                or not isinstance(rest_frames, (int, np.integer))
                or int(rest_frames) < 1):
            raise ValueError("rest_confirm_frames must be an integer >= 1")
        self.rest_confirm_frames = int(rest_frames)
        # Preserve the 60 Hz frame-count meaning as a rate-invariant rest dwell (s).
        self.rest_dwell = self.rest_confirm_frames / 60.
        self.started = False

    def start(self, hand_pos, hand_quat, tcp_pos, tcp_R, now):
        hp, hr = _hand(hand_pos, hand_quat)
        tp = _finite(tcp_pos, (3,), "tcp_pos")
        tr = _orthogonal(tcp_R, "tcp_R", proper=True)
        now = _time(now)
        self.hand_p0, self.hand_R0 = hp, hr
        self.tcp_p0, self.tcp_R0 = tp, tr
        self._raw_p, self._filtered_p, self._output_p = tp.copy(), tp.copy(), tp.copy()
        self._stage_p = tp.copy()
        self._raw_R, self._filtered_R, self._output_R = tr.copy(), tr.copy(), tr.copy()
        self._stage_R = tr.copy()
        self._rest_p, self._rest_R = tp.copy(), tr.copy()
        self._rest_dt_t = self._rest_dt_r = 0.
        self._last_tick = self._last_sample = now
        self._omega = self._omega_base
        self._speed_lin = 0.
        self._speed_ang = 0.
        self._moving_t = self._moving_r = False
        self.started = True

    def update(self, hand_pos, hand_quat, now):
        self._require_start()
        hp, hr = _hand(hand_pos, hand_quat)
        now = _time(now)
        if now < self._last_sample:
            raise ValueError("sample times must not go backwards")
        prev_p = self._raw_p
        prev_R = self._raw_R
        dt_sample = now - self._last_sample
        relative = (self.hand_R0.T @ hr if self.control_frame == "tool"
                    else hr @ self.hand_R0.T)
        mapped = self.rotation_map @ relative @ self.rotation_map.T
        self._raw_p = self.tcp_p0 + self.translation @ (hp - self.hand_p0)
        self._raw_R = (self.tcp_R0 @ mapped if self.control_frame == "tool"
                       else mapped @ self.tcp_R0)
        self._last_sample = now
        if self.alpha < 1. and dt_sample > 1e-6:
            if dt_sample <= 0.25:
                v_lin = float(np.linalg.norm(self._raw_p - prev_p)) / dt_sample
                v_ang = float(np.linalg.norm(
                    Rotation.from_matrix(prev_R.T @ self._raw_R).as_rotvec())) / dt_sample
                weight = float(-np.expm1(-dt_sample / self.FAST_SPEED_TAU))
                self._speed_lin += weight * (v_lin - self._speed_lin)
                self._speed_ang += weight * (v_ang - self._speed_ang)
            else:
                self._speed_lin = 0.
                self._speed_ang = 0.
            s_lin = (self._speed_lin - self.FAST_LIN_LOW) / (self.FAST_LIN_HIGH - self.FAST_LIN_LOW)
            s_ang = (self._speed_ang - self.FAST_ANG_LOW) / (self.FAST_ANG_HIGH - self.FAST_ANG_LOW)
            s = max(0., min(1., max(s_lin, s_ang)))
            u = s * s * (3. - 2. * s)
            self._omega = self._omega_base + u * (self._omega_fast - self._omega_base)

    def raw_target(self):
        self._require_start()
        return self._raw_p.copy(), self._raw_R.copy()

    def target(self, now):
        self._require_start()
        now = _time(now)
        if now < self._last_tick:
            raise ValueError("control times must not go backwards")
        dt = now - self._last_tick
        self._last_tick = now
        # Exact continuous-time critically-damped 2-pole low-pass filter (zeta=1).
        # Setting each real pole to omega = -120*ln(1-alpha) preserves the 60 Hz
        # steady-state group delay tau = 2/omega = 1/(-60*ln(1-alpha)), keeps exact
        # control-rate invariance, never overshoots or extrapolates past _raw_p/_raw_R,
        # and spreads coalesced wireless VR bursts smoothly across multi-tick gaps.
        if self.alpha == 1.:
            self._stage_p = self._raw_p.copy()
            self._filtered_p = self._raw_p.copy()
            self._stage_R = self._raw_R.copy()
            self._filtered_R = self._raw_R.copy()
        elif dt > 0.:
            omega = self._omega
            od = omega * dt
            decay = float(np.exp(-od))
            weight = float(-np.expm1(-od))
            od_decay = float(od * decay)
            d1 = self._stage_p - self._raw_p
            d2 = self._filtered_p - self._raw_p
            self._stage_p = self._stage_p - weight * d1
            self._filtered_p = self._filtered_p - weight * d2 + od_decay * d1
            phi1 = Rotation.from_matrix(self._raw_R.T @ self._stage_R).as_rotvec()
            phi2 = Rotation.from_matrix(self._raw_R.T @ self._filtered_R).as_rotvec()
            self._stage_R = self._raw_R @ Rotation.from_rotvec(decay * phi1).as_matrix()
            self._filtered_R = self._raw_R @ Rotation.from_rotvec(
                decay * phi2 + od_decay * phi1).as_matrix()
        # Compare complete poses with the held output while resting so subthreshold
        # input accumulates without drift. Once moving, re-latch rest only after the
        # filtered pose stays within the spatial t_in/r_in ball for rest_dwell seconds,
        # avoiding single-tick freeze/jump staircases during slow motion or 45 Hz VR beats.
        if self._moving_t:
            if np.linalg.norm(self._filtered_p - self._rest_p) > self.t_in:
                self._rest_p = self._filtered_p.copy()
                self._rest_dt_t = 0.
            else:
                self._rest_dt_t += dt
                if self._rest_dt_t >= self.rest_dwell - 1e-12:
                    self._moving_t = False
        elif np.linalg.norm(self._filtered_p - self._output_p) > self.t_out:
            self._moving_t = True
            self._rest_p = self._filtered_p.copy()
            self._rest_dt_t = 0.

        if self._moving_r:
            er_rest = np.linalg.norm(
                Rotation.from_matrix(self._rest_R.T @ self._filtered_R).as_rotvec())
            if er_rest > self.r_in:
                self._rest_R = self._filtered_R.copy()
                self._rest_dt_r = 0.
            else:
                self._rest_dt_r += dt
                if self._rest_dt_r >= self.rest_dwell - 1e-12:
                    self._moving_r = False
        else:
            er_out = np.linalg.norm(
                Rotation.from_matrix(self._output_R.T @ self._filtered_R).as_rotvec())
            if er_out > self.r_out:
                self._moving_r = True
                self._rest_R = self._filtered_R.copy()
                self._rest_dt_r = 0.

        if self._moving_t:
            self._output_p = self._filtered_p.copy()
        if self._moving_r:
            self._output_R = self._filtered_R.copy()
        return self._output_p.copy(), self._output_R.copy()

    def _require_start(self):
        if not self.started:
            raise RuntimeError("start must establish a grip anchor first")
