#!/usr/bin/env python3
"""
DM_IMU_EKF 可复现验证脚本

功能：
1. 默认模式：基于仓库源码 User_File/Algorithm/Quaternion/qekf.c 与
   User_File/Module/IMU/imu.c 的等精度 float32 镜像实现（含完全一致的
   P_INIT、Q1/Q2/R、lambda、卡方阈值、自适应增益、方向余弦门控、零偏限幅
   及 GyroOffset 逻辑），在 Bosch BMI088 手册量级噪声模型下执行 4 项数值验证，
   输出量化指标、PASS/FAIL 断言及 4 联验证报告图。
2. 实采回放模式（--vofa-bin）：直接回放板端 IMU_RAW_LOG 导出的 7 通道
   VOFA+ JustFloat 二进制文件 {gx, gy, gz, ax, ay, az, dt}。

用法：
  python tools/verify_imu_ekf.py
  python tools/verify_imu_ekf.py --out docs/verification_report.png --json metrics.json
  python tools/verify_imu_ekf.py --vofa-bin capture.bin --cutoff 0.1
"""

import argparse
import json
import math
import os
import struct
import time
from typing import Dict, List, Optional, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

RAD2DEG = np.float32(57.295779513)
DEG2RAD = np.float32(1.0 / 57.295779513)
HALF_PI = np.float32(1.5707963268)
TWO_PI = 2.0 * math.pi
G_ACC = 9.80665

# 达妙官方 DM-IMU-L1 说明书公开指标（25℃ 校准后一小时零漂）
DM_IMU_L1_YAW_DRIFT_DEG_PER_H = 12.686
DM_IMU_L1_YAW_DRIFT_DEG_PER_MIN = DM_IMU_L1_YAW_DRIFT_DEG_PER_H / 60.0

# Bosch BMI088 @ 116Hz BW 典型白噪声量级（0.014 °/s/√Hz * √(116*1.57) ≈ 0.19 °/s）
BMI088_GYRO_NOISE_STD_DEG_S = 0.20
BMI088_ACCEL_NOISE_STD_M_S2 = 0.03

# 与 User_File/Algorithm/Quaternion/qekf.c 完全一致的 P_INIT
P_INIT = np.array([
    [100000.0, 0.1, 0.1, 0.1, 0.1, 0.1],
    [0.1, 100000.0, 0.1, 0.1, 0.1, 0.1],
    [0.1, 0.1, 100000.0, 0.1, 0.1, 0.1],
    [0.1, 0.1, 0.1, 100000.0, 0.1, 0.1],
    [0.1, 0.1, 0.1, 0.1, 100.0, 0.1],
    [0.1, 0.1, 0.1, 0.1, 0.1, 100.0],
], dtype=np.float32)


def _inv_sqrt_f32(x: float) -> float:
    return (1.0 / math.sqrt(x)) if x > 0.0 else 0.0


def _m3_inv_f32(a: np.ndarray) -> Optional[np.ndarray]:
    a0, a1, a2 = float(a[0, 0]), float(a[0, 1]), float(a[0, 2])
    a3, a4, a5 = float(a[1, 0]), float(a[1, 1]), float(a[1, 2])
    a6, a7, a8 = float(a[2, 0]), float(a[2, 1]), float(a[2, 2])
    det = (a0 * (a4 * a8 - a5 * a7)
           - a1 * (a3 * a8 - a5 * a6)
           + a2 * (a3 * a7 - a4 * a6))
    if abs(det) < 1e-12:
        return None
    inv_det = 1.0 / det
    return np.array([
        [(a4 * a8 - a5 * a7) * inv_det, -(a1 * a8 - a2 * a7) * inv_det,  (a1 * a5 - a2 * a4) * inv_det],
        [-(a3 * a8 - a5 * a6) * inv_det, (a0 * a8 - a2 * a6) * inv_det, -(a0 * a5 - a2 * a3) * inv_det],
        [(a3 * a7 - a4 * a6) * inv_det, -(a0 * a7 - a1 * a6) * inv_det,  (a0 * a4 - a1 * a3) * inv_det],
    ], dtype=np.float32)


class QEKF:
    """User_File/Algorithm/Quaternion/qekf.c 的 float32 等价镜像。"""

    def __init__(self, Q1=10.0, Q2=0.001, R=1e7, lam=1.0, lpf=0.0,
                 enable_chi_square: bool = True):
        self.Q1 = np.float32(Q1)
        self.Q2 = np.float32(Q2)
        self.R = np.float32(R)
        self.lam = np.float32(1.0 if (lam > 1.0 or lam <= 0.0) else lam)
        self.acc_lpf_coef = np.float32(lpf)
        self.chi_thr = np.float32(1e-8)
        self.enable_chi_square = enable_chi_square

        self.inited = True
        self.converge_flag = 0
        self.stable_flag = 0
        self.error_count = 0
        self.update_count = 0

        self.xhat = np.array([1.0, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=np.float32)
        self.q = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float32)
        self.gyro_bias = np.zeros(3, dtype=np.float32)
        self.gyro = np.zeros(3, dtype=np.float32)
        self.accel = np.zeros(3, dtype=np.float32)
        self.P = P_INIT.copy()
        self.F = np.zeros((6, 6), dtype=np.float32)
        self.H = np.zeros((3, 6), dtype=np.float32)
        self.Q_mat = np.zeros((6, 6), dtype=np.float32)
        self.R_mat = np.diag(np.array([R, R, R], dtype=np.float32))
        self.eye6 = np.eye(6, dtype=np.float32)

        self.adaptive_gain = np.float32(1.0)
        self.chi_square = np.float32(0.0)
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.yaw_last = 0.0
        self.yaw_round_count = 0
        self.yaw_total = 0.0
        self.last_rejected = False

    def update(self, gx: float, gy: float, gz: float,
               ax: float, ay: float, az: float, dt: float) -> None:
        dt32 = np.float32(dt)
        gx_u = np.float32(gx) - self.gyro_bias[0]
        gy_u = np.float32(gy) - self.gyro_bias[1]
        gz_u = np.float32(gz) - self.gyro_bias[2]
        self.gyro[0], self.gyro[1], self.gyro[2] = gx_u, gy_u, gz_u

        hx = np.float32(0.5) * gx_u * dt32
        hy = np.float32(0.5) * gy_u * dt32
        hz = np.float32(0.5) * gz_u * dt32

        F = self.F
        F.fill(0.0)
        F[0, 0] = F[1, 1] = F[2, 2] = F[3, 3] = F[4, 4] = F[5, 5] = 1.0
        F[0, 1], F[0, 2], F[0, 3] = -hx, -hy, -hz
        F[1, 0], F[1, 2], F[1, 3] =  hx,  hz, -hy
        F[2, 0], F[2, 1], F[2, 3] =  hy, -hz,  hx
        F[3, 0], F[3, 1], F[3, 2] =  hz,  hy, -hx

        if self.update_count == 0:
            self.accel[0], self.accel[1], self.accel[2] = ax, ay, az
        c = self.acc_lpf_coef
        denom = dt32 + c
        w_old = c / denom
        w_new = dt32 / denom
        self.accel[0] = self.accel[0] * w_old + np.float32(ax) * w_new
        self.accel[1] = self.accel[1] * w_old + np.float32(ay) * w_new
        self.accel[2] = self.accel[2] * w_old + np.float32(az) * w_new

        ac0, ac1, ac2 = float(self.accel[0]), float(self.accel[1]), float(self.accel[2])
        a_norm_sq = ac0 * ac0 + ac1 * ac1 + ac2 * ac2
        a_inv = np.float32(_inv_sqrt_f32(a_norm_sq))
        z = np.array([self.accel[0] * a_inv,
                      self.accel[1] * a_inv,
                      self.accel[2] * a_inv], dtype=np.float32)

        gyro_norm = math.sqrt(float(gx_u * gx_u + gy_u * gy_u + gz_u * gz_u))
        accl_norm = math.sqrt(a_norm_sq)
        self.stable_flag = 1 if (gyro_norm < 0.3 and 9.3 < accl_norm < 10.3) else 0

        xhatminus = F @ self.xhat
        qm_sq = float(xhatminus[0] ** 2 + xhatminus[1] ** 2 + xhatminus[2] ** 2 + xhatminus[3] ** 2)
        qn = np.float32(_inv_sqrt_f32(qm_sq))
        xhatminus[0:4] *= qn
        q0, q1, q2, q3 = xhatminus[0], xhatminus[1], xhatminus[2], xhatminus[3]

        half_dt = dt32 * np.float32(0.5)
        F[0, 4], F[0, 5] =  q1 * half_dt,  q2 * half_dt
        F[1, 4], F[1, 5] = -q0 * half_dt,  q3 * half_dt
        F[2, 4], F[2, 5] = -q3 * half_dt, -q0 * half_dt
        F[3, 4], F[3, 5] =  q2 * half_dt, -q1 * half_dt

        self.P[4, 4] /= self.lam
        self.P[5, 5] /= self.lam
        if self.P[4, 4] > 10000.0:
            self.P[4, 4] = 10000.0
        if self.P[5, 5] > 10000.0:
            self.P[5, 5] = 10000.0

        Q_mat = self.Q_mat
        q1_dt = self.Q1 * dt32
        q2_dt = self.Q2 * dt32
        Q_mat[0, 0] = Q_mat[1, 1] = Q_mat[2, 2] = Q_mat[3, 3] = q1_dt
        Q_mat[4, 4] = Q_mat[5, 5] = q2_dt

        Pminus = F @ self.P @ F.T + Q_mat

        dq0, dq1, dq2, dq3 = 2.0 * q0, 2.0 * q1, 2.0 * q2, 2.0 * q3
        H = self.H
        H[0, 0], H[0, 1], H[0, 2], H[0, 3] = -dq2,  dq3, -dq0, dq1
        H[1, 0], H[1, 1], H[1, 2], H[1, 3] =  dq1,  dq0,  dq3, dq2
        H[2, 0], H[2, 1], H[2, 2], H[2, 3] =  dq0, -dq1, -dq2, dq3

        HT = H.T
        S = H @ Pminus @ HT + self.R_mat
        Sinv = _m3_inv_f32(S)
        self.last_rejected = False

        if Sinv is None:
            self.xhat = xhatminus
            self.P = Pminus
        else:
            hvec = np.array([
                2.0 * (q1 * q3 - q0 * q2),
                2.0 * (q0 * q1 + q2 * q3),
                q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3,
            ], dtype=np.float32)
            oc0 = math.acos(min(1.0, abs(float(hvec[0]))))
            oc1 = math.acos(min(1.0, abs(float(hvec[1]))))
            e = z - hvec

            if self.enable_chi_square:
                sinv_e = Sinv @ e
                chi = float(e[0] * sinv_e[0] + e[1] * sinv_e[1] + e[2] * sinv_e[2])
                self.chi_square = np.float32(chi)
                thr = float(self.chi_thr)
                reject = False

                if chi < 0.5 * thr:
                    self.converge_flag = 1

                if chi > thr and self.converge_flag:
                    if self.stable_flag:
                        self.error_count += 1
                    else:
                        self.error_count = 0

                    if self.error_count > 50:
                        self.converge_flag = 0
                        self.adaptive_gain = np.float32(1.0)
                    else:
                        reject = True
                else:
                    if chi > 0.1 * thr and self.converge_flag:
                        self.adaptive_gain = np.float32((thr - chi) / (0.9 * thr))
                    else:
                        self.adaptive_gain = np.float32(1.0)
                    self.error_count = 0
            else:
                reject = False
                self.adaptive_gain = np.float32(1.0)
                self.converge_flag = 1

            self.last_rejected = reject
            if reject:
                self.xhat = xhatminus
                self.P = Pminus
            else:
                K = (Pminus @ HT) @ Sinv
                K *= self.adaptive_gain
                K[4, :] *= np.float32(oc0 / float(HALF_PI))
                K[5, :] *= np.float32(oc1 / float(HALF_PI))

                corr = K @ e
                if self.converge_flag:
                    lim = np.float32(1e-2 * dt)
                    if corr[4] > lim:
                        corr[4] = lim
                    elif corr[4] < -lim:
                        corr[4] = -lim
                    if corr[5] > lim:
                        corr[5] = lim
                    elif corr[5] < -lim:
                        corr[5] = -lim
                corr[3] = 0.0

                self.xhat = xhatminus + corr
                self.P = Pminus - (K @ H) @ Pminus

        q_sq = float(self.xhat[0] ** 2 + self.xhat[1] ** 2 + self.xhat[2] ** 2 + self.xhat[3] ** 2)
        on = np.float32(_inv_sqrt_f32(q_sq))
        self.xhat[0:4] *= on
        self.q[0:4] = self.xhat[0:4]
        self.gyro_bias[0] = self.xhat[4]
        self.gyro_bias[1] = self.xhat[5]
        self.gyro_bias[2] = 0.0

        w, x, y, zq = float(self.q[0]), float(self.q[1]), float(self.q[2]), float(self.q[3])
        self.yaw = math.atan2(2.0 * (w * zq + x * y), 2.0 * (w * w + x * x) - 1.0) * float(RAD2DEG)
        self.roll = math.atan2(2.0 * (w * x + y * zq), 2.0 * (w * w + zq * zq) - 1.0) * float(RAD2DEG)
        s = max(-1.0, min(1.0, -2.0 * (x * zq - w * y)))
        self.pitch = math.asin(s) * float(RAD2DEG)

        if self.yaw - self.yaw_last > 180.0:
            self.yaw_round_count -= 1
        elif self.yaw - self.yaw_last < -180.0:
            self.yaw_round_count += 1
        self.yaw_total = 360.0 * self.yaw_round_count + self.yaw
        self.yaw_last = self.yaw
        self.update_count += 1


class GyroOffset:
    """User_File/Module/IMU/imu.c 中 FusionOffset 等价实现。"""

    def __init__(self, rate_hz: float = 500.0, cutoff_hz: float = 0.1,
                 timeout_s: float = 3.0, thresh_rad_s: float = 0.05236,
                 seed=(0.0, 0.0, 0.0)):
        self.filt_coef = 2.0 * math.pi * cutoff_hz / rate_hz
        self.timeout = int(timeout_s * rate_hz)
        self.thresh = thresh_rad_s
        self.timer = 0
        self.offset = [float(seed[0]), float(seed[1]), float(seed[2])]
        self.enabled = cutoff_hz > 0.0

    def apply(self, gx: float, gy: float, gz: float) -> Tuple[float, float, float]:
        gx -= self.offset[0]
        gy -= self.offset[1]
        gz -= self.offset[2]
        if not self.enabled:
            return gx, gy, gz
        if abs(gx) > self.thresh or abs(gy) > self.thresh or abs(gz) > self.thresh:
            self.timer = 0
            return gx, gy, gz
        if self.timer < self.timeout:
            self.timer += 1
            return gx, gy, gz
        self.offset[0] += gx * self.filt_coef
        self.offset[1] += gy * self.filt_coef
        self.offset[2] += gz * self.filt_coef
        return gx, gy, gz


def _quat_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ], dtype=np.float64)


def _euler_zyx_to_quat(roll_rad: float, pitch_rad: float, yaw_rad: float) -> np.ndarray:
    cr, sr = math.cos(0.5 * roll_rad), math.sin(0.5 * roll_rad)
    cp, sp = math.cos(0.5 * pitch_rad), math.sin(0.5 * pitch_rad)
    cy, sy = math.cos(0.5 * yaw_rad), math.sin(0.5 * yaw_rad)
    return np.array([
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ], dtype=np.float64)


def _expected_gravity_body(q: np.ndarray) -> np.ndarray:
    w, x, y, z = q
    return G_ACC * np.array([
        2.0 * (x * z - w * y),
        2.0 * (w * x + y * z),
        w * w - x * x - y * y + z * z,
    ], dtype=np.float64)


def _run_stream(gx: np.ndarray, gy: np.ndarray, gz: np.ndarray,
                ax: np.ndarray, ay: np.ndarray, az: np.ndarray,
                dt: float, cutoff_hz: float = 0.1,
                enable_chi_square: bool = True,
                record_stride: int = 1,
                rej_mask_eval: Optional[np.ndarray] = None):
    n = len(gx)
    ekf = QEKF(enable_chi_square=enable_chi_square)
    off = GyroOffset(rate_hz=1.0 / dt, cutoff_hz=cutoff_hz)

    m = (n + record_stride - 1) // record_stride
    roll_out = np.empty(m, dtype=np.float64)
    pitch_out = np.empty(m, dtype=np.float64)
    yaw_out = np.empty(m, dtype=np.float64)
    yaw_total_out = np.empty(m, dtype=np.float64)
    offz_out = np.empty(m, dtype=np.float64)
    rej_count = 0
    k = 0
    for i in range(n):
        cgx, cgy, cgz = off.apply(float(gx[i]), float(gy[i]), float(gz[i]))
        ekf.update(cgx, cgy, cgz, float(ax[i]), float(ay[i]), float(az[i]), dt)
        if ekf.last_rejected and (rej_mask_eval is None or rej_mask_eval[i]):
            rej_count += 1
        if i % record_stride == 0:
            roll_out[k] = ekf.roll
            pitch_out[k] = ekf.pitch
            yaw_out[k] = ekf.yaw
            yaw_total_out[k] = ekf.yaw_total
            offz_out[k] = off.offset[2]
            k += 1
    return roll_out, pitch_out, yaw_out, yaw_total_out, offz_out, rej_count


def test1_yaw_drift_ablation(rng: np.random.Generator, fs: float = 500.0) -> Dict:
    """Test 1: 5 分钟静置 + 残余零偏与温漂斜坡下 Yaw 漂移消融。"""
    dt = 1.0 / fs
    duration = 300.0
    n = int(duration * fs)
    t = np.arange(n, dtype=np.float64) * dt

    g_std = math.radians(BMI088_GYRO_NOISE_STD_DEG_S)
    a_std = BMI088_ACCEL_NOISE_STD_M_S2

    # 真实残余 Z 零偏 +0.0035 deg/s（≈0.21°/min）+ 线性温漂 +0.0004 deg/s/min
    bias_z_deg_s = 0.0035 + 0.0004 * (t / 60.0)
    gx = rng.normal(0.0, g_std, n)
    gy = rng.normal(0.0, g_std, n)
    gz = np.radians(bias_z_deg_s) + rng.normal(0.0, g_std, n)
    ax = rng.normal(0.0, a_std, n)
    ay = rng.normal(0.0, a_std, n)
    az = G_ACC + rng.normal(0.0, a_std, n)

    stride = 25  # 20Hz 绘图采样
    t_s = t[::stride]
    results = {}
    curves = {}
    for label, fc in [("no_online", 0.0), ("fc_0p02", 0.02), ("fc_0p1", 0.1)]:
        _, _, _, yaw_tot, _, _ = _run_stream(gx, gy, gz, ax, ay, az, dt,
                                            cutoff_hz=fc, record_stride=stride)
        final_deg = float(yaw_tot[-1])
        rate_min = abs(final_deg) / (duration / 60.0)
        rate_h = rate_min * 60.0
        p2p = float(np.max(yaw_tot) - np.min(yaw_tot))
        results[label] = {
            "cutoff_hz": fc,
            "final_yaw_deg": round(final_deg, 4),
            "drift_rate_deg_per_min": round(rate_min, 4),
            "drift_rate_deg_per_h": round(rate_h, 3),
            "peak_to_peak_deg": round(p2p, 4),
        }
        curves[label] = yaw_tot

    assert results["fc_0p1"]["drift_rate_deg_per_min"] < 0.1, (
        f"Test 1 failed: fc=0.1 drift {results['fc_0p1']['drift_rate_deg_per_min']} >= 0.1 deg/min"
    )
    assert results["fc_0p1"]["drift_rate_deg_per_min"] < results["fc_0p02"]["drift_rate_deg_per_min"], (
        "Test 1 failed: fc=0.1 should beat fc=0.02"
    )
    assert results["fc_0p1"]["peak_to_peak_deg"] < results["no_online"]["peak_to_peak_deg"], (
        "Test 1 failed: fc=0.1 p2p should beat no_online"
    )
    return {"duration_s": duration, "t": t_s, "curves": curves, "metrics": results}


def _trap_pulse(t: np.ndarray, t0: float, t1: float, amp: float, ramp: float = 0.04) -> np.ndarray:
    out = np.zeros_like(t, dtype=np.float64)
    up = (t >= t0) & (t < t0 + ramp)
    flat = (t >= t0 + ramp) & (t <= t1 - ramp)
    dn = (t > t1 - ramp) & (t <= t1)
    out[up] = amp * (t[up] - t0) / ramp
    out[flat] = amp
    out[dn] = amp * (t1 - t[dn]) / ramp
    return out


def test2_chi_square_rejection(rng: np.random.Generator, fs: float = 500.0) -> Dict:
    """Test 2: 机器人启停加减速冲击抗扰验证（卡方检验 ON vs OFF）。"""
    dt = 1.0 / fs
    duration = 35.0
    n = int(duration * fs)
    t = np.arange(n, dtype=np.float64) * dt

    g_std = math.radians(BMI088_GYRO_NOISE_STD_DEG_S)
    a_std = BMI088_ACCEL_NOISE_STD_M_S2

    gx = rng.normal(0.0, g_std, n)
    gy = rng.normal(0.0, g_std, n)
    gz = rng.normal(0.0, g_std, n)
    ax = rng.normal(0.0, a_std, n)
    ay = rng.normal(0.0, a_std, n)
    az = G_ACC + rng.normal(0.0, a_std, n)

    pulses = [
        (6.0, 7.8, 6.0),
        (10.0, 11.8, -6.0),
        (14.5, 16.5, 8.0),
        (19.0, 21.0, -8.0),
    ]
    ax_true = np.zeros(n, dtype=np.float64)
    for t0, t1, amp in pulses:
        ax_true += _trap_pulse(t, t0, t1, amp, ramp=0.04)
    ax += ax_true
    pulse_mask = np.abs(ax_true) > 0.5

    _, pitch_on, _, _, _, rej_in_pulses = _run_stream(
        gx, gy, gz, ax, ay, az, dt,
        cutoff_hz=0.1, enable_chi_square=True,
        record_stride=1, rej_mask_eval=pulse_mask
    )
    _, pitch_off, _, _, _, _ = _run_stream(
        gx, gy, gz, ax, ay, az, dt,
        cutoff_hz=0.1, enable_chi_square=False,
        record_stride=1
    )

    peak_on = float(np.max(np.abs(pitch_on[pulse_mask])))
    rmse_on = float(np.sqrt(np.mean(pitch_on[pulse_mask] ** 2)))
    peak_off = float(np.max(np.abs(pitch_off[pulse_mask])))
    rmse_off = float(np.sqrt(np.mean(pitch_off[pulse_mask] ** 2)))
    rej_ratio_pct = 100.0 * rej_in_pulses / float(np.sum(pulse_mask))
    red_factor = peak_off / max(peak_on, 1e-6)

    assert peak_on < 1.0, f"Test 2 failed: Chi-square ON peak pitch error {peak_on:.3f} >= 1.0 deg"
    assert red_factor >= 5.0, (
        f"Test 2 failed: expected >=5x reduction, got ON={peak_on:.3f}, OFF={peak_off:.3f} ({red_factor:.2f}x)"
    )
    assert rej_ratio_pct >= 90.0, (
        f"Test 2 failed: pulse rejection ratio {rej_ratio_pct:.2f}% < 90%"
    )

    stride = 5
    return {
        "duration_s": duration,
        "t": t[::stride],
        "pulses": pulses,
        "pitch_on": pitch_on[::stride],
        "pitch_off": pitch_off[::stride],
        "metrics": {
            "chi_on_peak_deg": round(peak_on, 4),
            "chi_on_rmse_deg": round(rmse_on, 4),
            "chi_off_peak_deg": round(peak_off, 4),
            "chi_off_rmse_deg": round(rmse_off, 4),
            "rejection_ratio_in_pulses_pct": round(rej_ratio_pct, 2),
            "peak_reduction_factor": round(red_factor, 2),
        },
    }


def _trap_angle_deg(ts: float, t0: float, v_max: float, t_flat: float, t_ramp: float) -> float:
    """梯形角速度轮廓的解析积分，总转角 = v_max * (t_flat + t_ramp)。"""
    tau = ts - t0
    if tau <= 0.0:
        return 0.0
    if tau < t_ramp:
        return 0.5 * (v_max / t_ramp) * tau * tau
    if tau < t_ramp + t_flat:
        return 0.5 * v_max * t_ramp + v_max * (tau - t_ramp)
    if tau < 2.0 * t_ramp + t_flat:
        rem = (2.0 * t_ramp + t_flat) - tau
        return v_max * (t_flat + t_ramp) - 0.5 * (v_max / t_ramp) * rem * rem
    return v_max * (t_flat + t_ramp)


def test3_dynamic_tracking_multiturn(rng: np.random.Generator, fs: float = 500.0) -> Dict:
    """Test 3: 三轴大角度耦合动态跟踪 + 连续多圈航向回零（0 -> +720° -> 0°）。"""
    dt = 1.0 / fs
    duration = 60.0
    n = int(duration * fs)
    t = np.arange(n, dtype=np.float64) * dt

    roll_true = np.zeros(n, dtype=np.float64)
    pitch_true = np.zeros(n, dtype=np.float64)
    yaw_true_tot = np.zeros(n, dtype=np.float64)
    q_true = np.zeros((n, 4), dtype=np.float64)

    t_start = 5.0
    t_end = 39.08
    w_ramp = 0.15

    for i in range(n):
        ts = t[i]
        if t_start <= ts <= t_end:
            if ts < t_start + w_ramp:
                env = (ts - t_start) / w_ramp
            elif ts > t_end - w_ramp:
                env = (t_end - ts) / w_ramp
            else:
                env = 1.0
            r_deg = 30.0 * env * math.sin(TWO_PI * 0.25 * (ts - t_start))
            p_deg = 25.0 * env * math.sin(TWO_PI * 0.20 * (ts - t_start))
        else:
            r_deg = 0.0
            p_deg = 0.0
        y_deg = (_trap_angle_deg(ts, 5.0, 45.0, 15.92, 0.08)
                 - _trap_angle_deg(ts, 23.0, 45.0, 15.92, 0.08))
        roll_true[i] = r_deg
        pitch_true[i] = p_deg
        yaw_true_tot[i] = y_deg
        q_true[i] = _euler_zyx_to_quat(math.radians(r_deg), math.radians(p_deg), math.radians(y_deg))

    gx = np.zeros(n, dtype=np.float64)
    gy = np.zeros(n, dtype=np.float64)
    gz = np.zeros(n, dtype=np.float64)
    ax = np.zeros(n, dtype=np.float64)
    ay = np.zeros(n, dtype=np.float64)
    az = np.zeros(n, dtype=np.float64)

    for i in range(n):
        if i > 0:
            qp = q_true[i - 1]
            qinv = np.array([qp[0], -qp[1], -qp[2], -qp[3]], dtype=np.float64)
            qrel = _quat_mul(qinv, q_true[i])
            if qrel[0] < 0.0:
                qrel = -qrel
            vn = math.sqrt(qrel[1] ** 2 + qrel[2] ** 2 + qrel[3] ** 2)
            if vn > 1e-12:
                ang = 2.0 * math.atan2(vn, qrel[0])
                scale = (ang / vn) / dt
                gx[i], gy[i], gz[i] = qrel[1] * scale, qrel[2] * scale, qrel[3] * scale
        ab = _expected_gravity_body(q_true[i])
        ax[i], ay[i], az[i] = ab[0], ab[1], ab[2]

    g_std = math.radians(BMI088_GYRO_NOISE_STD_DEG_S)
    a_std = BMI088_ACCEL_NOISE_STD_M_S2
    gx += rng.normal(0.0, g_std, n)
    gy += rng.normal(0.0, g_std, n)
    gz += rng.normal(0.0, g_std, n)
    ax += rng.normal(0.0, a_std, n)
    ay += rng.normal(0.0, a_std, n)
    az += rng.normal(0.0, a_std, n)

    roll_est, pitch_est, yaw_est, yaw_tot_est, _, _ = _run_stream(
        gx, gy, gz, ax, ay, az, dt, cutoff_hz=0.1, enable_chi_square=True, record_stride=1
    )

    roll_err = roll_est - roll_true
    pitch_err = pitch_est - pitch_true
    roll_rmse = float(np.sqrt(np.mean(roll_err ** 2)))
    pitch_rmse = float(np.sqrt(np.mean(pitch_err ** 2)))
    roll_max = float(np.max(np.abs(roll_err)))
    pitch_max = float(np.max(np.abs(pitch_err)))
    yaw_tot_max_step = float(np.max(np.abs(np.diff(yaw_tot_est))))
    return_zero_err = float(abs(yaw_tot_est[-1] - yaw_true_tot[-1]))
    yaw_tot_rmse = float(np.sqrt(np.mean((yaw_tot_est - yaw_true_tot) ** 2)))

    assert roll_rmse < 0.5, f"Test 3 failed: roll RMSE {roll_rmse:.3f} >= 0.5 deg"
    assert pitch_rmse < 0.5, f"Test 3 failed: pitch RMSE {pitch_rmse:.3f} >= 0.5 deg"
    assert yaw_tot_max_step < 1.0, f"Test 3 failed: yaw_total step {yaw_tot_max_step:.3f} >= 1.0 deg"
    assert return_zero_err < 1.0, f"Test 3 failed: return zero err {return_zero_err:.3f} >= 1.0 deg"

    stride = 10
    return {
        "duration_s": duration,
        "t": t[::stride],
        "yaw_wrapped": yaw_est[::stride],
        "yaw_total": yaw_tot_est[::stride],
        "yaw_true_tot": yaw_true_tot[::stride],
        "roll_err": roll_err[::stride],
        "pitch_err": pitch_err[::stride],
        "metrics": {
            "roll_rmse_deg": round(roll_rmse, 4),
            "roll_max_deg": round(roll_max, 4),
            "pitch_rmse_deg": round(pitch_rmse, 4),
            "pitch_max_deg": round(pitch_max, 4),
            "yaw_total_rmse_deg": round(yaw_tot_rmse, 4),
            "yaw_total_max_step_deg": round(yaw_tot_max_step, 4),
            "return_to_zero_err_deg": round(return_zero_err, 4),
        },
    }


def test4_thermal_bias_step_recovery(rng: np.random.Generator, fs: float = 500.0) -> Dict:
    """Test 4: 运动-静止交替 + 突发温漂阶跃（+0.15°/s = 9°/min）下 Z 轴零偏重收敛。"""
    dt = 1.0 / fs
    duration = 90.0
    n = int(duration * fs)
    t = np.arange(n, dtype=np.float64) * dt

    g_std = math.radians(BMI088_GYRO_NOISE_STD_DEG_S)
    a_std = BMI088_ACCEL_NOISE_STD_M_S2

    omega_z_deg_s = np.zeros(n, dtype=np.float64)
    move_mask = (t >= 15.0) & (t < 35.0)
    omega_z_deg_s[move_mask] = 60.0 * np.sin(TWO_PI * 0.25 * (t[move_mask] - 15.0))

    true_bias_z_deg_s = np.zeros(n, dtype=np.float64)
    true_bias_z_deg_s[t >= 15.0] = 0.15  # 突发 +0.15°/s 温漂阶跃

    gx = rng.normal(0.0, g_std, n)
    gy = rng.normal(0.0, g_std, n)
    gz = np.radians(omega_z_deg_s + true_bias_z_deg_s) + rng.normal(0.0, g_std, n)
    ax = rng.normal(0.0, a_std, n)
    ay = rng.normal(0.0, a_std, n)
    az = G_ACC + rng.normal(0.0, a_std, n)

    _, _, _, yaw_tot_on, offz_on, _ = _run_stream(gx, gy, gz, ax, ay, az, dt,
                                                  cutoff_hz=0.1, record_stride=1)
    _, _, _, yaw_tot_off, _, _ = _run_stream(gx, gy, gz, ax, ay, az, dt,
                                             cutoff_hz=0.0, record_stride=1)

    offz_deg_s = np.degrees(offz_on)
    idx_50 = int(50.0 * fs)
    idx_35 = int(35.0 * fs)
    bias_err_at_50 = float(abs(offz_deg_s[idx_50] - 0.15))
    post_conv_dur_min = (duration - 50.0) / 60.0
    drift_on_post = float(abs(yaw_tot_on[-1] - yaw_tot_on[idx_50]) / post_conv_dur_min)
    drift_off_post = float(abs(yaw_tot_off[-1] - yaw_tot_off[idx_50]) / post_conv_dur_min)
    # 以 t=35s 停下时刻归零比较停下后的累积漂移
    post_yaw_on = yaw_tot_on - yaw_tot_on[idx_35]
    post_yaw_off = yaw_tot_off - yaw_tot_off[idx_35]

    assert bias_err_at_50 < 0.01, (
        f"Test 4 failed: bias error at t=50s is {bias_err_at_50:.4f} >= 0.01 deg/s"
    )
    assert drift_on_post < 0.1, (
        f"Test 4 failed: post-convergence drift {drift_on_post:.4f} >= 0.1 deg/min"
    )

    stride = 10
    return {
        "duration_s": duration,
        "t": t[::stride],
        "true_bias_z_deg_s": true_bias_z_deg_s[::stride],
        "est_bias_z_deg_s": offz_deg_s[::stride],
        "post_yaw_on": post_yaw_on[::stride],
        "post_yaw_off": post_yaw_off[::stride],
        "metrics": {
            "bias_step_deg_s": 0.15,
            "est_bias_at_50s_deg_s": round(float(offz_deg_s[idx_50]), 4),
            "bias_err_at_50s_deg_s": round(bias_err_at_50, 4),
            "post_conv_drift_on_deg_per_min": round(drift_on_post, 4),
            "post_conv_drift_off_deg_per_min": round(drift_off_post, 4),
            "drift_reduction_factor": round(drift_off_post / max(drift_on_post, 1e-6), 1),
        },
    }


def plot_report(t1: Dict, t2: Dict, t3: Dict, t4: Dict, out_path: str) -> None:
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False

    fig, axes = plt.subplots(2, 2, figsize=(14, 9.2), dpi=180)
    fig.patch.set_facecolor("white")
    fig.suptitle(
        "DM_IMU_EKF 数值验证报告（6状态四元数EKF + FusionOffset，500Hz，BMI088 噪声模型）",
        fontsize=14, fontweight="bold", y=0.975, color="#1a1a1a"
    )

    # Panel 1: 5 min Yaw drift ablation vs Damiao DM-IMU-L1 datasheet slope
    ax1 = axes[0, 0]
    tm = t1["t"] / 60.0
    m1 = t1["metrics"]
    ax1.plot(tm, t1["curves"]["no_online"], color="#d62728", lw=1.6,
             label=f"无在线跟踪 ({m1['no_online']['drift_rate_deg_per_min']:.3f}°/min)")
    ax1.plot(tm, DM_IMU_L1_YAW_DRIFT_DEG_PER_MIN * tm, color="#7f7f7f", lw=1.5, ls="--",
             label=f"官方 DM-IMU-L1 手册斜率 ({DM_IMU_L1_YAW_DRIFT_DEG_PER_MIN:.3f}°/min = 12.686°/h)")
    ax1.plot(tm, t1["curves"]["fc_0p02"], color="#ff7f0e", lw=1.7,
             label=f"在线跟踪 fc=0.02Hz ({m1['fc_0p02']['drift_rate_deg_per_min']:.3f}°/min)")
    ax1.plot(tm, t1["curves"]["fc_0p1"], color="#1f77b4", lw=2.0,
             label=f"默认 fc=0.1Hz ({m1['fc_0p1']['drift_rate_deg_per_min']:.3f}°/min)")
    ax1.set_title("① 5 分钟静置 + 温漂斜坡：Yaw 漂移消融对比", fontsize=11.5, fontweight="bold")
    ax1.set_xlabel("时间 (min)")
    ax1.set_ylabel("Yaw 累计漂移 (°)")
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="upper left", fontsize=8.3, framealpha=0.92)
    ax1.text(
        0.98, 0.05,
        f"默认 fc=0.1Hz 峰峰值: {m1['fc_0p1']['peak_to_peak_deg']:.3f}°\n"
        f"等效 1h 零漂: {m1['fc_0p1']['drift_rate_deg_per_h']:.2f}°/h",
        transform=ax1.transAxes, ha="right", va="bottom", fontsize=8.3,
        bbox=dict(boxstyle="round,pad=0.35", facecolor="#eef6ff", edgecolor="#1f77b4", alpha=0.9)
    )

    # Panel 2: Linear acceleration/braking pulse rejection (Chi-square ON vs OFF)
    ax2 = axes[0, 1]
    m2 = t2["metrics"]
    for idx_p, (p0, p1, _) in enumerate(t2["pulses"]):
        ax2.axvspan(p0, p1, color="#ffe8cc", alpha=0.65,
                    label="加减速冲击脉冲 (±6~8 m/s²)" if idx_p == 0 else None)
    ax2.plot(t2["t"], t2["pitch_off"], color="#d62728", lw=1.3, alpha=0.9,
             label=f"关闭卡方检验 (峰值 {m2['chi_off_peak_deg']:.2f}°)")
    ax2.plot(t2["t"], t2["pitch_on"], color="#1f77b4", lw=1.8,
             label=f"开启卡方检验 (峰值 {m2['chi_on_peak_deg']:.2f}°)")
    ax2.set_title("② 启停加减速冲击抗扰：卡方检验 ON vs OFF", fontsize=11.5, fontweight="bold")
    ax2.set_xlabel("时间 (s)")
    ax2.set_ylabel("Pitch 姿态误差 (°)")
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc="upper right", fontsize=8.3, framealpha=0.92)
    ax2.text(
        0.02, 0.05,
        f"峰值抑制倍数: {m2['peak_reduction_factor']:.1f}×\n"
        f"脉冲期拒收率: {m2['rejection_ratio_in_pulses_pct']:.1f}%",
        transform=ax2.transAxes, ha="left", va="bottom", fontsize=8.3,
        bbox=dict(boxstyle="round,pad=0.35", facecolor="#eef6ff", edgecolor="#1f77b4", alpha=0.9)
    )

    # Panel 3: Multi-turn yaw & dynamic roll/pitch error
    ax3 = axes[1, 0]
    m3 = t3["metrics"]
    ax3.plot(t3["t"], t3["yaw_wrapped"], color="#aec7e8", lw=1.0, alpha=0.85,
             label="Yaw 单圈 (±180° 折叠)")
    ax3.plot(t3["t"], t3["yaw_true_tot"], color="#2ca02c", lw=2.2, ls="--",
             label="Yaw 真值 (0→+720°→0°)")
    ax3.plot(t3["t"], t3["yaw_total"], color="#1f77b4", lw=1.5,
             label="YawTotalAngle 解算值")
    ax3.set_title("③ 三轴耦合动态跟踪 + 连续多圈航向回零", fontsize=11.5, fontweight="bold")
    ax3.set_xlabel("时间 (s)")
    ax3.set_ylabel("航向角 (°)")
    ax3.grid(True, alpha=0.3)
    ax3.legend(loc="upper right", fontsize=8.2, framealpha=0.92)
    ax3.text(
        0.02, 0.05,
        f"Roll RMSE: {m3['roll_rmse_deg']:.3f}°  |  Pitch RMSE: {m3['pitch_rmse_deg']:.3f}°\n"
        f"回零误差: {m3['return_to_zero_err_deg']:.3f}°  |  最大单步: {m3['yaw_total_max_step_deg']:.3f}°",
        transform=ax3.transAxes, ha="left", va="bottom", fontsize=8.1,
        bbox=dict(boxstyle="round,pad=0.35", facecolor="#eefaf0", edgecolor="#2ca02c", alpha=0.9)
    )

    # Panel 4: Thermal bias step recovery (dual axis: offset estimate + post-stop yaw drift)
    ax4 = axes[1, 1]
    m4 = t4["metrics"]
    ax4.axvspan(15.0, 35.0, color="#e6e6e6", alpha=0.65, label="Z轴运动期 (±60°/s)")
    ax4.axvline(38.0, color="#9467bd", ls=":", lw=1.2, label="静止满3s触发跟踪 (t=38s)")
    ax4.plot(t4["t"], t4["true_bias_z_deg_s"], color="#2ca02c", lw=1.8, ls="--",
             label="真实 Z 轴零偏 (阶跃 +0.15°/s)")
    ax4.plot(t4["t"], t4["est_bias_z_deg_s"], color="#1f77b4", lw=2.0,
             label="估计 runtime_gyro_offset[2]")
    ax4.set_title("④ 突发温漂阶跃 (+0.15°/s)：Z 轴零偏重收敛", fontsize=11.5, fontweight="bold")
    ax4.set_xlabel("时间 (s)")
    ax4.set_ylabel("Z 轴零偏 (°/s)")
    ax4.set_ylim(-0.02, 0.21)
    ax4.grid(True, alpha=0.3)

    ax4_r = ax4.twinx()
    post_mask = t4["t"] >= 35.0
    ax4_r.plot(t4["t"][post_mask], t4["post_yaw_off"][post_mask], color="#d62728", lw=1.2, ls="-.",
               alpha=0.85, label=f"无跟踪停后漂移 ({m4['post_conv_drift_off_deg_per_min']:.2f}°/min)")
    ax4_r.plot(t4["t"][post_mask], t4["post_yaw_on"][post_mask], color="#ff7f0e", lw=1.4,
               label=f"开启跟踪停后漂移 ({m4['post_conv_drift_on_deg_per_min']:.3f}°/min)")
    ax4_r.set_ylabel("停后 Yaw 累积漂移 (°)", color="#555555")
    ax4_r.set_ylim(-0.5, 9.5)

    lines1, labels1 = ax4.get_legend_handles_labels()
    lines2, labels2 = ax4_r.get_legend_handles_labels()
    ax4.legend(lines1 + lines2, labels1 + labels2, loc="upper left", fontsize=7.6, framealpha=0.92)
    ax4.text(
        0.98, 0.16,
        f"t=50s 零偏残差: {m4['bias_err_at_50s_deg_s']:.4f}°/s\n"
        f"收敛后漂移压低: {m4['drift_reduction_factor']:.0f}×",
        transform=ax4.transAxes, ha="right", va="bottom", fontsize=8.1,
        bbox=dict(boxstyle="round,pad=0.35", facecolor="#eef6ff", edgecolor="#1f77b4", alpha=0.95)
    )

    plt.tight_layout(rect=[0.0, 0.0, 1.0, 0.945])
    out_dir = os.path.dirname(os.path.abspath(out_path))
    if out_dir and not os.path.exists(out_dir):
        os.makedirs(out_dir, exist_ok=True)
    fig.savefig(out_path, dpi=180)
    plt.close(fig)


def replay_vofa_raw_bin(bin_path: str, cutoff_hz: float) -> Dict:
    """回放板端 IMU_RAW_LOG 导出的 7 通道 JustFloat 二进制文件 {gx,gy,gz,ax,ay,az,dt}。"""
    tail = b"\x00\x00\x80\x7f"
    with open(bin_path, "rb") as f:
        buf = f.read()
    chunks = buf.split(tail)
    frames: List[Tuple[float, ...]] = []
    for ch in chunks:
        if len(ch) == 28:
            frames.append(struct.unpack("<7f", ch))
    if len(frames) < 100:
        raise ValueError(f"有效 7 通道 JustFloat 帧数不足 ({len(frames)})，请确认启用 IMU_RAW_LOG")

    arr = np.asarray(frames, dtype=np.float64)
    gx, gy, gz = arr[:, 0], arr[:, 1], arr[:, 2]
    ax, ay, az = arr[:, 3], arr[:, 4], arr[:, 5]
    dt_arr = arr[:, 6]
    valid_dt = dt_arr[(dt_arr > 0.0) & (dt_arr < 0.05)]
    mean_dt = float(np.mean(valid_dt)) if len(valid_dt) > 0 else 0.002
    rate_hz = 1.0 / mean_dt

    ekf = QEKF()
    off = GyroOffset(rate_hz=rate_hz, cutoff_hz=cutoff_hz)
    yaw_tot = np.empty(len(arr), dtype=np.float64)
    for i in range(len(arr)):
        dt_i = float(dt_arr[i]) if (0.0 < dt_arr[i] < 0.05) else mean_dt
        cgx, cgy, cgz = off.apply(float(gx[i]), float(gy[i]), float(gz[i]))
        ekf.update(cgx, cgy, cgz, float(ax[i]), float(ay[i]), float(az[i]), dt_i)
        yaw_tot[i] = ekf.yaw_total

    total_s = float(np.sum(np.clip(dt_arr, 1e-4, 0.05)))
    drift_rate = abs(float(yaw_tot[-1] - yaw_tot[0])) / (total_s / 60.0)
    p2p = float(np.max(yaw_tot) - np.min(yaw_tot))
    return {
        "frames": len(arr),
        "duration_s": round(total_s, 2),
        "mean_rate_hz": round(rate_hz, 1),
        "cutoff_hz": cutoff_hz,
        "yaw_drift_deg_per_min": round(drift_rate, 4),
        "yaw_peak_to_peak_deg": round(p2p, 4),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="DM_IMU_EKF 可复现验证脚本")
    parser.add_argument("--out", default="docs/verification_report.png", help="输出 4 联验证图路径")
    parser.add_argument("--json", default="", help="可选：保存指标 JSON 路径")
    parser.add_argument("--seed", type=int, default=42, help="随机种子（默认 42）")
    parser.add_argument("--vofa-bin", default="", help="回放板端 IMU_RAW_LOG JustFloat 二进制文件")
    parser.add_argument("--cutoff", type=float, default=0.1, help="回放模式 FusionOffset 截止频率 Hz")
    args = parser.parse_args()

    if args.vofa_bin:
        res = replay_vofa_raw_bin(args.vofa_bin, args.cutoff)
        print(json.dumps(res, ensure_ascii=False, indent=2))
        return

    t0 = time.perf_counter()
    rng = np.random.default_rng(args.seed)

    print("=== DM_IMU_EKF 数值验证开始 (fs=500Hz, seed=%d) ===" % args.seed)
    t1 = test1_yaw_drift_ablation(rng)
    print("[PASS] Test 1 (5min 静置+温漂消融):", json.dumps(t1["metrics"], ensure_ascii=False))

    t2 = test2_chi_square_rejection(rng)
    print("[PASS] Test 2 (强线加速度卡方抗扰):", json.dumps(t2["metrics"], ensure_ascii=False))

    t3 = test3_dynamic_tracking_multiturn(rng)
    print("[PASS] Test 3 (三轴动态+±720°回零):", json.dumps(t3["metrics"], ensure_ascii=False))

    t4 = test4_thermal_bias_step_recovery(rng)
    print("[PASS] Test 4 (突发温漂阶跃重收敛):", json.dumps(t4["metrics"], ensure_ascii=False))

    plot_report(t1, t2, t3, t4, args.out)
    elapsed = time.perf_counter() - t0
    print(f"已生成验证图: {args.out} (耗时 {elapsed:.2f}s)")

    summary = {
        "seed": args.seed,
        "fs_hz": 500.0,
        "noise_model": {
            "gyro_std_deg_s": BMI088_GYRO_NOISE_STD_DEG_S,
            "accel_std_m_s2": BMI088_ACCEL_NOISE_STD_M_S2,
        },
        "dm_imu_l1_ref": {
            "yaw_drift_deg_per_h": DM_IMU_L1_YAW_DRIFT_DEG_PER_H,
            "yaw_drift_deg_per_min": round(DM_IMU_L1_YAW_DRIFT_DEG_PER_MIN, 4),
        },
        "test1_yaw_drift_ablation": t1["metrics"],
        "test2_chi_square_rejection": t2["metrics"],
        "test3_dynamic_tracking_multiturn": t3["metrics"],
        "test4_thermal_bias_step_recovery": t4["metrics"],
        "elapsed_s": round(elapsed, 2),
    }
    if args.json:
        with open(args.json, "w", encoding="utf-8", newline="\n") as f:
            json.dump(summary, f, ensure_ascii=False, indent=2)
    print("=== SUMMARY JSON ===")
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
