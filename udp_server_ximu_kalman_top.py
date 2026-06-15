"""Top-view x-IMU motion tracker with RTS Kalman-smoothed XY positions.

Offline Rauch-Tung-Striebel smoother — forward + backward pass, zero phase lag.

Press 'R' to Record  |  'T' to Stop & Process (or Replay)  |  'C' to Clear
"""

from __future__ import annotations

import re
import socket
import time
from dataclasses import dataclass, field
from threading import Lock, Thread
from typing import Optional

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation
from scipy.signal import savgol_filter


# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------
UDP_IP = "0.0.0.0"
UDP_PORT = 5000
BUFFER_SIZE = 1024

SAMPLE_RATE = 100
DT = 1.0 / SAMPLE_RATE

CALIBRATION_SAMPLES = 200
MAX_RECORD_SAMPLES = int(60 * SAMPLE_RATE)

STATIONARY_ACCEL_THRESHOLD = 0.05   # g  (XY plane only)
STATIONARY_GYRO_THRESHOLD  = 3.0    # deg/s — previne ZUPT durante curvas reais
ZUPT_WINDOW = 10
ZUPT_DECAY = 0.0

ANIMATION_INTERVAL = 50    # ms
ANIMATION_SPEED = 3.4

# Kalman smoother — calibrated for human movements at 50 Hz
# Higher KF_ACCEL_NOISE → less smoothing, more faithful to fast direction changes
KF_ACCEL_NOISE = 0.6    # m/s²  — equilibrio entre suavização e fidelidade ao movimento humano
KF_POS_NOISE   = 0.02   # m

# Yaw offset para alinhar o frame magnético do BNO055 com o frame físico da mesa.
# Ajustar até o movimento físico em +X aparecer como +X no plot.
# Referência: se o movimento aparece em -Y → YAW_OFFSET_DEG = 90
YAW_OFFSET_DEG = 90.0


# ---------------------------------------------------------------------------
# State container
# ---------------------------------------------------------------------------
@dataclass
class AppState:
    is_recording:   bool = False
    is_calibrating: bool = True
    is_animating:   bool = False
    animation_frame: int = 0

    recording_buffer: list = field(default_factory=list)
    cal_buf_accel:    list = field(default_factory=list)
    cal_buf_gyro:     list = field(default_factory=list)
    cal_buf_quat:     list = field(default_factory=list)

    gyro_bias:     np.ndarray = field(default_factory=lambda: np.zeros(3))
    gravity_earth: np.ndarray = field(default_factory=lambda: np.zeros(3))

    processed_xy: Optional[np.ndarray] = None   # (N, 2) smoothed positions
    lock: Lock = field(default_factory=Lock)


# ---------------------------------------------------------------------------
# Packet parsing
# ---------------------------------------------------------------------------
_PACKET_RE = re.compile(r"Accel\[(.*?)\] Gyro\[(.*?)\] Quat\[(.*?)\]")


def parse_packet(raw: str) -> Optional[tuple[np.ndarray, np.ndarray, np.ndarray]]:
    """Return (accel_g, gyro_dps, quat) or None if packet format is unrecognised."""
    m = _PACKET_RE.search(raw)
    if not m:
        return None
    return (
        np.fromstring(m.group(1), sep=','),
        np.fromstring(m.group(2), sep=','),
        np.fromstring(m.group(3), sep=','),
    )


# ---------------------------------------------------------------------------
# Quaternion math
# ---------------------------------------------------------------------------
def quat_conjugate(q: np.ndarray) -> np.ndarray:
    return np.array([q[0], -q[1], -q[2], -q[3]])


def quat_multiply(q1: np.ndarray, q2: np.ndarray) -> np.ndarray:
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return np.array([
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2,
    ])


def quat_rotate(v: np.ndarray, q: np.ndarray) -> np.ndarray:
    qv = np.array([0.0, v[0], v[1], v[2]])
    return quat_multiply(quat_multiply(q, qv), quat_conjugate(q))[1:]


# ---------------------------------------------------------------------------
# RTS Kalman smoother — offline, zero phase lag
# ---------------------------------------------------------------------------
def rts_smoother_xy(
    positions: np.ndarray,
    dt: float,
    accel_noise: float,
    pos_noise: float,
) -> np.ndarray:
    """Rauch-Tung-Striebel smoother on a (N, 2) position sequence.

    State vector: [px, py, vx, vy].
    Observation:  [px, py].

    Forward Kalman pass stores all filtered estimates; backward RTS pass
    combines them into the minimum-variance smoothed trajectory with zero
    phase lag — equivalent to what sosfiltfilt does for linear filters.
    """
    N = len(positions)
    dt2, dt3, dt4 = dt ** 2, dt ** 3, dt ** 4

    F = np.array([[1, 0, dt, 0],
                  [0, 1,  0, dt],
                  [0, 0,  1,  0],
                  [0, 0,  0,  1]], dtype=float)

    H = np.array([[1, 0, 0, 0],
                  [0, 1, 0, 0]], dtype=float)

    # Discrete white-noise acceleration model for Q
    q = accel_noise ** 2
    Q = q * np.array([[dt4 / 4, 0,       dt3 / 2, 0      ],
                      [0,       dt4 / 4, 0,       dt3 / 2],
                      [dt3 / 2, 0,       dt2,     0      ],
                      [0,       dt3 / 2, 0,       dt2    ]])

    R = (pos_noise ** 2) * np.eye(2)

    # Storage for forward pass
    xs_f = np.zeros((N, 4))      # filtered states
    Ps_f = np.zeros((N, 4, 4))   # filtered covariances
    xs_p = np.zeros((N, 4))      # predicted states
    Ps_p = np.zeros((N, 4, 4))   # predicted covariances

    # --- Forward Kalman pass ---
    x = np.array([positions[0, 0], positions[0, 1], 0.0, 0.0])
    P = np.eye(4)

    for i in range(N):
        xp = F @ x
        Pp = F @ P @ F.T + Q
        xs_p[i], Ps_p[i] = xp, Pp

        S = H @ Pp @ H.T + R
        K = Pp @ H.T @ np.linalg.inv(S)
        x = xp + K @ (positions[i] - H @ xp)
        P = (np.eye(4) - K @ H) @ Pp
        xs_f[i], Ps_f[i] = x, P

    # --- Backward RTS smoothing pass ---
    xs_s = xs_f.copy()
    Ps_s = Ps_f.copy()

    for i in range(N - 2, -1, -1):
        G = Ps_f[i] @ F.T @ np.linalg.inv(Ps_p[i + 1])
        xs_s[i] = xs_f[i] + G @ (xs_s[i + 1] - xs_p[i + 1])
        Ps_s[i] = Ps_f[i] + G @ (Ps_s[i + 1] - Ps_p[i + 1]) @ G.T

    return xs_s[:, :2]


def align_to_x_axis(xy: np.ndarray) -> np.ndarray:
    """Rotate trajectory so the net displacement vector aligns with +X axis.

    The shape and relative distances are preserved — only the global orientation
    changes. Useful when the BNO055 heading reference varies between sessions.
    """
    delta = xy[-1] - xy[0]
    if np.linalg.norm(delta) < 1e-6:
        return xy
    theta = np.arctan2(delta[1], delta[0])
    c, s = np.cos(-theta), np.sin(-theta)
    R = np.array([[c, -s], [s, c]])
    return (R @ (xy - xy[0]).T).T


# ---------------------------------------------------------------------------
# Processing pipeline (identical to udp_server_ximu + RTS smoother on XY)
# ---------------------------------------------------------------------------
def process_recorded_data(state: AppState) -> None:
    """Run the 8-step inertial pipeline, then RTS-smooth the XY track."""
    with state.lock:
        if len(state.recording_buffer) < 50:
            print("⚠ Not enough data")
            return
        data = state.recording_buffer.copy()

    N = len(data)
    print(f"\n{'='*60}")
    print(f"Processing: {N} samples ({N / SAMPLE_RATE:.1f}s)")
    print(f"{'='*60}")

    accel_array = np.array([s[0] for s in data])
    gyro_array  = np.array([s[1] for s in data])
    quat_array  = np.array([s[2] for s in data])
    timestamps  = np.array([s[3] for s in data])

    dts = np.clip(np.diff(timestamps), DT * 0.5, DT * 3.0)

    print("1/9  BNO055 quaternions + earth-frame gravity removal…")
    quat = quat_array
    # Rotate to earth frame first, then subtract gravity measured in earth frame.
    # Avoids gravity leakage into XY when sensor tilts during motion — the main
    # cause of Y artifacts with the old sensor-frame bias subtraction approach.
    acc_earth = np.array([quat_rotate(accel_array[i], quat[i]) for i in range(N)])
    acc_earth -= state.gravity_earth

    print("2/9  Stationary boundary detection…")
    stat_raw = np.linalg.norm(acc_earth, axis=1) < (STATIONARY_ACCEL_THRESHOLD * 9.81)
    lead = 0
    while lead < N and stat_raw[lead]:
        lead += 1
    trail = N - 1
    while trail >= 0 and stat_raw[trail]:
        trail -= 1

    print("3/9  Savitzky-Golay smoothing (moving segment only)…")
    moving = slice(lead, trail + 1)
    if (trail - lead) > 21:
        acc_earth[moving] = savgol_filter(
            acc_earth[moving], window_length=11, polyorder=3, axis=0)

    print("4/9  DC removal (moving segment mean subtraction)…")
    # HP filter (0.05 Hz) was removed: its 3.2s time constant causes ringing that
    # dominates the first half of a 5s movement, creating the initial spike artifact.
    # Mean subtraction removes the same DC component (residual gravity after
    # gravity_earth subtraction) without any edge transients. Valid because movements
    # that start and end at rest have near-zero mean acceleration by definition.
    if (trail - lead) > 20:
        acc_earth[moving] -= np.mean(acc_earth[moving], axis=0)

    acc_earth[:lead] = 0.0
    acc_earth[trail + 1:] = 0.0

    print("5/9  Stationary detection (ZUPT)…")
    acc_mag_xy = np.linalg.norm(acc_earth[:, :2], axis=1)
    gyro_mag   = np.linalg.norm(np.radians(gyro_array - state.gyro_bias), axis=1)
    stat = (acc_mag_xy < STATIONARY_ACCEL_THRESHOLD * 9.81) & \
           (gyro_mag   < np.radians(STATIONARY_GYRO_THRESHOLD))

    print("6/9  Trapezoidal velocity integration…")
    vel = np.zeros((N, 3))
    for i in range(1, N):
        vel[i] = vel[i - 1] + (acc_earth[i] + acc_earth[i - 1]) * dts[i - 1] / 2.0
        if i >= ZUPT_WINDOW and np.all(stat[i - ZUPT_WINDOW:i + 1]):
            vel[i] *= ZUPT_DECAY

    # Passo 7 (HP filter na velocidade) removido: para movimentos contínuos de ~5s,
    # a velocidade de cruzeiro é DC e seria atenuada pelo filtro, distorcendo o
    # deslocamento real. O HP na aceleração (passo 4) já remove leakage de gravidade.

    print("8/9  Trapezoidal position integration…")
    pos = np.zeros((N, 3))
    for i in range(1, N):
        pos[i] = pos[i - 1] + (vel[i] + vel[i - 1]) * dts[i - 1] / 2.0

    print("9/9  RTS Kalman smoother (XY)…")
    xy = rts_smoother_xy(pos[:, :2], DT, KF_ACCEL_NOISE, KF_POS_NOISE)

    if YAW_OFFSET_DEG != 0.0:
        theta = np.radians(YAW_OFFSET_DEG)
        c, s = np.cos(theta), np.sin(theta)
        R = np.array([[c, -s], [s, c]])
        xy = (R @ xy.T).T

    xy = align_to_x_axis(xy)

    state.processed_xy = xy
    state.is_animating = True
    state.animation_frame = 0

    final = state.processed_xy[-1]
    stationary_pct = 100 * np.sum(stat) / N
    print(f"\n{'='*60}")
    print(f"✓ Complete | Stationary: {stationary_pct:.0f}%")
    print(f"Final XY: [{final[0]:.3f}, {final[1]:.3f}] m")
    print(f"{'='*60}\n")


# ---------------------------------------------------------------------------
# UDP server
# ---------------------------------------------------------------------------
def udp_server(state: AppState) -> None:
    """Receive UDP packets, calibrate, then fill recording_buffer."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((UDP_IP, UDP_PORT))
    print(f"UDP listening on {UDP_IP}:{UDP_PORT}")
    print("Calibrating… keep device still\n")

    while True:
        try:
            raw, _ = sock.recvfrom(BUFFER_SIZE)
            parsed = parse_packet(raw.decode('utf-8', errors='ignore').strip())
            if parsed is None:
                continue

            accel_g, gyro_dps, quat_raw = parsed
            ts = time.time()

            if state.is_calibrating:
                if np.linalg.norm(gyro_dps) < 5.0:
                    state.cal_buf_accel.append(accel_g)
                    state.cal_buf_gyro.append(gyro_dps)
                    state.cal_buf_quat.append(quat_raw)

                if len(state.cal_buf_accel) >= CALIBRATION_SAMPLES:
                    state.gyro_bias = np.mean(state.cal_buf_gyro, axis=0)
                    # Compute gravity in earth frame — correct regardless of sensor tilt
                    acc_arr  = np.array(state.cal_buf_accel)
                    quat_arr = np.array(state.cal_buf_quat)
                    acc_earth_cal = np.array([quat_rotate(acc_arr[i], quat_arr[i])
                                              for i in range(len(acc_arr))])
                    state.gravity_earth = np.mean(acc_earth_cal, axis=0)
                    state.is_calibrating = False
                    print(f"\n{'='*60}")
                    print("✓ Calibration complete")
                    print(f"Gravity (earth frame): {state.gravity_earth}")
                    print(f"Gyro bias:  {state.gyro_bias} deg/s")
                    print(f"{'='*60}\n")
                    state.is_recording = True
                    print("Recording… Press 'T' to stop\n")
                continue

            if state.is_recording:
                with state.lock:
                    if len(state.recording_buffer) < MAX_RECORD_SAMPLES:
                        state.recording_buffer.append((accel_g, gyro_dps, quat_raw, ts))

        except Exception as e:
            print(f"UDP error: {e}")


# ---------------------------------------------------------------------------
# Visualization — top view only
# ---------------------------------------------------------------------------
def build_figure() -> tuple:
    fig, ax = plt.subplots(figsize=(8, 8))
    fig.suptitle("x-IMU Top View — Kalman XY", fontsize=14, fontweight='bold')
    ax.set_title("Top View (XY)")
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.grid(True, alpha=0.3)
    ax.set_aspect('equal')

    (line,) = ax.plot([], [], 'b-', linewidth=2)
    scat    = ax.scatter([], [], c='red', s=100, marker='o')
    ax.scatter([0], [0], c='green', s=150, marker='*')

    fig.text(
        0.5, 0.01,
        "R — Record  |  T — Stop & Process (or Replay)  |  C — Clear",
        ha='center', fontsize=10, style='italic',
        bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.5),
    )
    plt.tight_layout()
    return fig, ax, line, scat


def make_updater(state: AppState, fig, ax, line, scat):
    """Return the FuncAnimation callback, closing over state and plot objects."""

    def update(_frame):
        # --- title ---
        if state.is_calibrating:
            fig.suptitle(
                f"CALIBRATING… ({len(state.cal_buf_accel)}/{CALIBRATION_SAMPLES}) — keep still",
                fontsize=13, fontweight='bold', color='orange',
            )
        elif state.is_recording:
            dur = len(state.recording_buffer) / SAMPLE_RATE
            fig.suptitle(
                f"RECORDING… {dur:.1f}s ({len(state.recording_buffer)} samples)",
                fontsize=13, fontweight='bold', color='red',
            )
        elif state.is_animating and state.processed_xy is not None:
            pct = state.animation_frame / len(state.processed_xy) * 100
            fig.suptitle(
                f"PLAYBACK {pct:.0f}% | {state.animation_frame / SAMPLE_RATE:.2f}s",
                fontsize=13, fontweight='bold', color='blue',
            )
        elif state.processed_xy is not None:
            p = state.processed_xy[-1]
            fig.suptitle(
                f"Complete | XY [{p[0]:.3f}, {p[1]:.3f}] m",
                fontsize=13, fontweight='bold', color='green',
            )
        else:
            fig.suptitle("Ready — Press 'R' to record",
                         fontsize=13, fontweight='bold', color='blue')

        # --- data ---
        if state.processed_xy is None:
            return line, scat

        if state.is_animating:
            spf = max(1, int((ANIMATION_INTERVAL / 1000.0) * SAMPLE_RATE * ANIMATION_SPEED))
            state.animation_frame = min(
                state.animation_frame + spf,
                len(state.processed_xy) - 1,
            )
            if state.animation_frame >= len(state.processed_xy) - 1:
                state.is_animating = False
            xy = state.processed_xy[:state.animation_frame + 1]
        else:
            xy = state.processed_xy

        xs, ys = xy[:, 0], xy[:, 1]
        line.set_data(xs, ys)
        scat.set_offsets([[xs[-1], ys[-1]]])

        m = 0.3
        ax.set_xlim(min(xs.min() - m, -0.2), max(xs.max() + m, 0.2))
        ax.set_ylim(min(ys.min() - m, -0.2), max(ys.max() + m, 0.2))

        return line, scat

    return update


def make_key_handler(state: AppState):
    def on_key(event):
        if event.key in ('r', 'R'):
            if state.is_calibrating:
                print("⚠ Still calibrating…"); return
            if state.is_recording:
                print("⚠ Already recording"); return
            with state.lock:
                state.recording_buffer.clear()
            state.processed_xy = None
            state.is_animating = False
            state.animation_frame = 0
            state.cal_buf_accel.clear()
            state.cal_buf_gyro.clear()
            state.cal_buf_quat.clear()
            state.is_calibrating = True
            print(f"\nRecalibrating… keep still ({CALIBRATION_SAMPLES} samples)\n")

        elif event.key in ('t', 'T'):
            if state.is_recording:
                state.is_recording = False
                print(f"\nStopped ({len(state.recording_buffer)} samples)")
                Thread(target=process_recorded_data, args=(state,), daemon=True).start()
            elif state.processed_xy is not None and not state.is_animating:
                state.is_animating = True
                state.animation_frame = 0
                print("\nRestarting playback…\n")

        elif event.key in ('c', 'C'):
            with state.lock:
                state.recording_buffer.clear()
            state.processed_xy = None
            state.is_recording = state.is_animating = False
            state.animation_frame = 0
            print("\nCleared\n")

    return on_key


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------
def main() -> None:
    state = AppState()
    fig, ax, line, scat = build_figure()
    fig.canvas.mpl_connect('key_press_event', make_key_handler(state))
    Thread(target=udp_server, args=(state,), daemon=True).start()
    ani = FuncAnimation(  # noqa: F841 — must stay in scope to prevent GC
        fig,
        make_updater(state, fig, ax, line, scat),
        interval=ANIMATION_INTERVAL,
        blit=False,
        cache_frame_data=False,
    )
    plt.show()


if __name__ == '__main__':
    main()
