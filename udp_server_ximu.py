"""x-IMU Motion Tracking — Improved Pipeline

Press 'R' to Record  |  'T' to Stop & Process (or Replay)  |  'C' to Clear
"""

import socket
import re
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from threading import Thread, Lock
import time
from scipy import signal
from scipy.signal import savgol_filter

# ==========================================
# CONFIGURATION
# ==========================================
UDP_IP   = "0.0.0.0"
UDP_PORT = 5000
BUFFER_SIZE = 1024

SAMPLE_RATE = 50.0
DT          = 1.0 / SAMPLE_RATE

# HP filter — 0.05Hz permite movimentos até ~20s sem atenuar
HP_FILTER_CUTOFF = 0.05
HP_FILTER_ORDER  = 2

CALIBRATION_SAMPLES  = 200
MAX_RECORD_DURATION  = 60
MAX_RECORD_SAMPLES   = int(MAX_RECORD_DURATION * SAMPLE_RATE)

# ZUPT
STATIONARY_ACCEL_THRESHOLD = 0.05   # g (0.49 m/s²)
STATIONARY_GYRO_THRESHOLD  = 3.0    # deg/s
ZUPT_WINDOW                = 10
ZUPT_DECAY                 = 0.05   # velocidade residual após ZUPT (5%)

# Animation
ANIMATION_INTERVAL = 50
ANIMATION_SPEED    = 3.4

# ==========================================
# GLOBAL STATE
# ==========================================
is_recording   = False
is_calibrating = True
is_animating   = False
animation_frame    = 0
recording_buffer   = []
cal_buf_accel      = []
cal_buf_gyro       = []
gyro_bias          = np.zeros(3)
accel_bias         = np.zeros(3)
processed_trajectory  = None
processed_quaternions = None
data_lock = Lock()

# ==========================================
# PACKET PARSING
# ==========================================
_PATTERN = re.compile(r"Accel\[(.*?)\] Gyro\[(.*?)\] Quat\[(.*?)\]")

def parse_packet(line):
    m = _PATTERN.search(line)
    if not m:
        return None
    accel = np.array([float(x) for x in m.group(1).split(',')], dtype=float)
    gyro  = np.array([float(x) for x in m.group(2).split(',')], dtype=float)
    quat  = np.array([float(x) for x in m.group(3).split(',')], dtype=float)
    return accel, gyro, quat

# ==========================================
# QUATERNION MATH
# ==========================================
def quaternion_conjugate(q):
    return np.array([q[0], -q[1], -q[2], -q[3]])

def quaternion_multiply(q1, q2):
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return np.array([
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2
    ])

def quaternion_rotate(v, q):
    qv = np.array([0, v[0], v[1], v[2]])
    return quaternion_multiply(quaternion_multiply(q, qv), quaternion_conjugate(q))[1:]

def quaternion_to_rotation_matrix(q):
    w, x, y, z = q
    return np.array([
        [1 - 2*(y**2 + z**2), 2*(x*y - w*z),       2*(x*z + w*y)      ],
        [2*(x*y + w*z),        1 - 2*(x**2 + z**2), 2*(y*z - w*x)      ],
        [2*(x*z - w*y),        2*(y*z + w*x),       1 - 2*(x**2 + y**2)]
    ])

# ==========================================
# PROCESSING PIPELINE
# ==========================================
def process_recorded_data():
    global processed_trajectory, processed_quaternions, is_animating, animation_frame

    with data_lock:
        if len(recording_buffer) < 50:
            print("⚠ Not enough data")
            return
        data = recording_buffer.copy()

    N = len(data)
    print(f"\n{'='*60}")
    print(f"Processing: {N} samples ({N/SAMPLE_RATE:.1f}s)")
    print(f"{'='*60}")

    accel_array = np.array([s[0] for s in data])
    gyro_array  = np.array([s[1] for s in data])
    quat_array  = np.array([s[2] for s in data])
    timestamps  = np.array([s[3] for s in data])

    # DT real entre amostras — corrige gaps de pacotes perdidos
    dts = np.diff(timestamps)
    dts = np.clip(dts, DT * 0.5, DT * 3.0)

    # Bias removal
    accel = accel_array - accel_bias
    gyro  = np.radians(gyro_array - gyro_bias)

    # STEP 1 — Quaternion direto do BNO055
    print("1/8 BNO055 quaternions...")
    quat = quat_array

    # STEP 2 — Rotação para frame terrestre
    print("2/8 Earth frame rotation...")
    acc_earth = np.zeros((N, 3))
    for i in range(N):
        acc_earth[i] = quaternion_rotate(accel[i], quat[i])

    # STEP 3 — Savitzky-Golay: suaviza ruído preservando forma do sinal
    print("3/8 Savitzky-Golay smoothing...")
    if N > 21:
        acc_earth = savgol_filter(acc_earth, window_length=11, polyorder=3, axis=0)

    # STEP 4 — HP filter para remover drift de baixa frequência
    print("4/8 HP filter acceleration...")
    if N > 20:
        sos = signal.butter(HP_FILTER_ORDER,
                            HP_FILTER_CUTOFF / (0.5 * SAMPLE_RATE),
                            'highpass', output='sos')
        acc_earth = signal.sosfiltfilt(sos, acc_earth, axis=0)

    # STEP 5 — Detecção de repouso (ZUPT)
    print("5/8 Stationary detection...")
    acc_mag  = np.linalg.norm(acc_earth, axis=1)
    gyro_mag = np.linalg.norm(gyro, axis=1)
    stat = (acc_mag  < STATIONARY_ACCEL_THRESHOLD * 9.81) & \
           (gyro_mag < np.radians(STATIONARY_GYRO_THRESHOLD))

    # STEP 6 — Integração trapezoidal de velocidade + ZUPT suave
    print("6/8 Trapezoidal velocity integration...")
    vel = np.zeros((N, 3))
    for i in range(1, N):
        dt_i = dts[i - 1]
        # Regra trapezoidal: erro O(DT²) vs Euler O(DT)
        vel[i] = vel[i - 1] + (acc_earth[i] + acc_earth[i - 1]) * dt_i / 2.0
        # ZUPT suave: decaimento em vez de reset abrupto
        if i >= ZUPT_WINDOW and np.all(stat[i - ZUPT_WINDOW:i + 1]):
            vel[i] *= ZUPT_DECAY

    # STEP 7 — HP filter velocidade
    print("7/8 HP filter velocity...")
    if N > 20:
        vel = signal.sosfiltfilt(sos, vel, axis=0)

    # STEP 8 — Integração trapezoidal de posição
    print("8/8 Trapezoidal position integration...")
    pos = np.zeros((N, 3))
    for i in range(1, N):
        dt_i = dts[i - 1]
        pos[i] = pos[i - 1] + (vel[i] + vel[i - 1]) * dt_i / 2.0

    processed_trajectory  = pos
    processed_quaternions = quat
    is_animating   = True
    animation_frame = 0

    stationary_pct = 100 * np.sum(stat) / N
    print(f"\n{'='*60}")
    print(f"✓ Complete | Stationary: {stationary_pct:.0f}%")
    print(f"Final:        [{pos[-1,0]:.3f}, {pos[-1,1]:.3f}, {pos[-1,2]:.3f}] m")
    print(f"Displacement: {np.max(np.linalg.norm(pos, axis=1)):.3f} m")
    print(f"Path length:  {np.sum(np.linalg.norm(np.diff(pos, axis=0), axis=1)):.3f} m")
    print(f"{'='*60}\n")

# ==========================================
# UDP SERVER
# ==========================================
def udp_server():
    global is_calibrating, is_recording, gyro_bias, accel_bias

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((UDP_IP, UDP_PORT))
    print(f"UDP Server listening on {UDP_IP}:{UDP_PORT}")
    print("Calibrating... keep device still\n")

    while True:
        try:
            data, _ = sock.recvfrom(BUFFER_SIZE)
            parsed = parse_packet(data.decode('utf-8', errors='ignore').strip())
            if parsed is None:
                continue

            accel_g, gyro_dps, quat_raw = parsed
            timestamp = time.time()

            if is_calibrating:
                # Rejeita amostras com movimento durante calibração
                if np.linalg.norm(gyro_dps) < 5.0:
                    cal_buf_accel.append(accel_g)
                    cal_buf_gyro.append(gyro_dps)

                if len(cal_buf_accel) >= CALIBRATION_SAMPLES:
                    gyro_bias  = np.mean(cal_buf_gyro,  axis=0)
                    accel_bias = np.mean(cal_buf_accel, axis=0)
                    is_calibrating = False
                    print(f"\n{'='*60}")
                    print("✓ Calibration complete")
                    print(f"Accel bias: {accel_bias}")
                    print(f"Gyro bias:  {gyro_bias} deg/s")
                    print(f"{'='*60}\n")
                    is_recording = True
                    print("Recording started... Press 'T' to stop\n")
                continue

            if is_recording:
                with data_lock:
                    if len(recording_buffer) < MAX_RECORD_SAMPLES:
                        recording_buffer.append((accel_g, gyro_dps, quat_raw, timestamp))

        except Exception as e:
            print(f"UDP Error: {e}")

# ==========================================
# VISUALIZATION
# ==========================================
fig = plt.figure(figsize=(14, 10))
fig.suptitle("x-IMU Motion Tracking", fontsize=16, fontweight='bold')

ax_3d   = fig.add_subplot(221, projection='3d')
ax_top  = fig.add_subplot(222)
ax_side = fig.add_subplot(223)
ax_front= fig.add_subplot(224)

for ax, title, xl, yl in [
    (ax_top,   'Top View (XY)',   'X (m)', 'Y (m)'),
    (ax_side,  'Side View (XZ)',  'X (m)', 'Z (m)'),
    (ax_front, 'Front View (YZ)', 'Y (m)', 'Z (m)'),
]:
    ax.set_title(title); ax.set_xlabel(xl); ax.set_ylabel(yl)
    ax.grid(True, alpha=0.3); ax.set_aspect('equal')

ax_3d.set_title('3D Trajectory')
ax_3d.set_xlabel('X (m)'); ax_3d.set_ylabel('Y (m)'); ax_3d.set_zlabel('Z (m)')
ax_3d.grid(True, alpha=0.3)

line_3d,   = ax_3d.plot([], [], [], 'b-', linewidth=2, label='Trajectory')
scat_3d    = ax_3d.scatter([], [], [], c='red', s=100, marker='o', label='Current')
quiver_x   = ax_3d.quiver([], [], [], [], [], [], color='red',   linewidth=2, label='X')
quiver_y   = ax_3d.quiver([], [], [], [], [], [], color='green', linewidth=2, label='Y')
quiver_z   = ax_3d.quiver([], [], [], [], [], [], color='blue',  linewidth=2, label='Z')

line_top,  = ax_top.plot([],  [], 'b-', linewidth=2)
scat_top   = ax_top.scatter([], [], c='red', s=100, marker='o')
line_side, = ax_side.plot([], [], 'b-', linewidth=2)
scat_side  = ax_side.scatter([], [], c='red', s=100, marker='o')
line_front,= ax_front.plot([],[], 'b-', linewidth=2)
scat_front = ax_front.scatter([], [], c='red', s=100, marker='o')

for ax in [ax_3d, ax_top, ax_side, ax_front]:
    if hasattr(ax, 'scatter'):
        pass
ax_3d.scatter([0],[0],[0], c='green', s=150, marker='*', label='Origin')
ax_top.scatter([0],[0],    c='green', s=150, marker='*')
ax_side.scatter([0],[0],   c='green', s=150, marker='*')
ax_front.scatter([0],[0],  c='green', s=150, marker='*')
ax_3d.legend(loc='upper right', fontsize=8)
plt.tight_layout()


def update_plot(frame):
    global is_animating, animation_frame, quiver_x, quiver_y, quiver_z

    if is_calibrating:
        fig.suptitle(f"CALIBRATING... ({len(cal_buf_accel)}/{CALIBRATION_SAMPLES}) — keep still",
                     fontsize=13, fontweight='bold', color='orange')
    elif is_recording:
        dur = len(recording_buffer) / SAMPLE_RATE
        fig.suptitle(f"RECORDING... {dur:.1f}s ({len(recording_buffer)} samples)",
                     fontsize=13, fontweight='bold', color='red')
    elif is_animating and processed_trajectory is not None:
        pct = animation_frame / len(processed_trajectory) * 100
        fig.suptitle(f"PLAYBACK {pct:.0f}% | {animation_frame/SAMPLE_RATE:.2f}s",
                     fontsize=13, fontweight='bold', color='blue')
    elif processed_trajectory is not None:
        p = processed_trajectory[-1]
        fig.suptitle(f"Complete | Pos [{p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f}] m",
                     fontsize=13, fontweight='bold', color='green')
    else:
        fig.suptitle("Ready — Press 'R' to record",
                     fontsize=13, fontweight='bold', color='blue')

    current_quat = None
    if is_animating and processed_trajectory is not None:
        spf = max(1, int((ANIMATION_INTERVAL / 1000.0) * SAMPLE_RATE * ANIMATION_SPEED))
        animation_frame += spf
        if animation_frame >= len(processed_trajectory):
            animation_frame = len(processed_trajectory) - 1
            is_animating = False
        xs = processed_trajectory[:animation_frame+1, 0]
        ys = processed_trajectory[:animation_frame+1, 1]
        zs = processed_trajectory[:animation_frame+1, 2]
        current_quat = processed_quaternions[animation_frame]
    elif processed_trajectory is not None:
        xs = processed_trajectory[:, 0]
        ys = processed_trajectory[:, 1]
        zs = processed_trajectory[:, 2]
        current_quat = processed_quaternions[-1]
    else:
        xs = ys = zs = np.array([])

    if len(xs) == 0:
        return line_3d, scat_3d, line_top, scat_top, line_side, scat_side, line_front, scat_front

    line_3d.set_data(xs, ys); line_3d.set_3d_properties(zs)
    scat_3d._offsets3d = ([xs[-1]], [ys[-1]], [zs[-1]])

    if current_quat is not None:
        R   = quaternion_to_rotation_matrix(current_quat)
        L   = 0.3
        p   = np.array([xs[-1], ys[-1], zs[-1]])
        quiver_x.remove(); quiver_y.remove(); quiver_z.remove()
        quiver_x = ax_3d.quiver(*p, *(R[:,0]*L), color='red',   linewidth=2.5, alpha=0.9)
        quiver_y = ax_3d.quiver(*p, *(R[:,1]*L), color='green', linewidth=2.5, alpha=0.9)
        quiver_z = ax_3d.quiver(*p, *(R[:,2]*L), color='blue',  linewidth=2.5, alpha=0.9)

    line_top.set_data(xs, ys);   scat_top.set_offsets([[xs[-1], ys[-1]]])
    line_side.set_data(xs, zs);  scat_side.set_offsets([[xs[-1], zs[-1]]])
    line_front.set_data(ys, zs); scat_front.set_offsets([[ys[-1], zs[-1]]])

    m = 0.3
    xl = (min(xs.min()-m, -0.2), max(xs.max()+m, 0.2))
    yl = (min(ys.min()-m, -0.2), max(ys.max()+m, 0.2))
    zl = (min(zs.min()-m, -0.2), max(zs.max()+m, 0.2))
    ax_3d.set_xlim(*xl); ax_3d.set_ylim(*yl); ax_3d.set_zlim(*zl)
    ax_top.set_xlim(*xl);  ax_top.set_ylim(*yl)
    ax_side.set_xlim(*xl); ax_side.set_ylim(*zl)
    ax_front.set_xlim(*yl);ax_front.set_ylim(*zl)

    return line_3d, scat_3d, line_top, scat_top, line_side, scat_side, line_front, scat_front


def on_key(event):
    global is_recording, recording_buffer, processed_trajectory, processed_quaternions
    global is_animating, animation_frame, is_calibrating, cal_buf_accel, cal_buf_gyro
    global gyro_bias, accel_bias

    if event.key in ['r', 'R']:
        if is_calibrating:
            print("⚠ Still calibrating..."); return
        if is_recording:
            print("⚠ Already recording"); return
        with data_lock:
            recording_buffer.clear()
        processed_trajectory = processed_quaternions = None
        is_animating = False; animation_frame = 0
        cal_buf_accel.clear(); cal_buf_gyro.clear()
        is_calibrating = True
        print(f"\nRecalibrating... keep still ({CALIBRATION_SAMPLES} samples)\n")

    elif event.key in ['t', 'T']:
        if is_recording:
            is_recording = False
            print(f"\nStopped ({len(recording_buffer)} samples)")
            Thread(target=process_recorded_data, daemon=True).start()
        elif processed_trajectory is not None and not is_animating:
            is_animating = True; animation_frame = 0
            print("\nRestarting playback...\n")

    elif event.key in ['c', 'C']:
        with data_lock:
            recording_buffer.clear()
        processed_trajectory = processed_quaternions = None
        is_recording = is_animating = False; animation_frame = 0
        print("\nCleared\n")


fig.canvas.mpl_connect('key_press_event', on_key)
fig.text(0.5, 0.01, "R — Record  |  T — Stop & Process (or Replay)  |  C — Clear",
         ha='center', fontsize=10, style='italic',
         bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.5))

Thread(target=udp_server, daemon=True).start()
ani = FuncAnimation(fig, update_plot, interval=ANIMATION_INTERVAL, blit=False, cache_frame_data=False)
plt.show()
