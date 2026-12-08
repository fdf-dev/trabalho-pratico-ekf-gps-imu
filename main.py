"""
Fusão GPS + IMU com Filtro de Kalman Estendido (EKF) - modelo 2D de veículo.

Estado:   x = [px, py, v, psi, bg]
            px, py : posição em metros (ENU local)
            v      : velocidade escalar (m/s)
            psi    : orientação (rad), 0 = eixo x (Leste)
            bg     : bias do giroscópio (rad/s)
Entradas: w  = velocidade angular do giroscópio (rad/s)
          a  = aceleração longitudinal (m/s^2)
Medidas:  z = [px, py, v]  (GPS, ~1 Hz)

Uso:
    python ekf_gps_imu.py --synthetic                 # testa com dados simulados
    python ekf_gps_imu.py --data pasta_sensor_logger/ # dados reais (CSV do Sensor Logger)
Opções úteis: --dropout 40 70 (simula perda de GPS entre 40 s e 70 s)
"""
import argparse
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt


# ----------------------------------------------------------------- EKF
class EKF:
    def __init__(self, x0, P0, q_w=0.02, q_a=0.5, q_bg=1e-4, sigma_pos=3.0, sigma_v=0.5):
        self.x = np.array(x0, dtype=float)
        self.P = np.array(P0, dtype=float)
        self.q_w, self.q_a, self.q_bg = q_w, q_a, q_bg
        self.R = np.diag([sigma_pos**2, sigma_pos**2, sigma_v**2])

    def predict(self, w, a, dt):
        px, py, v, psi, bg = self.x
        w_c = w - bg                                   # giro corrigido do bias
        self.x = np.array([px + v * np.cos(psi) * dt,
                           py + v * np.sin(psi) * dt,
                           v + a * dt,
                           psi + w_c * dt,
                           bg])
        # Jacobiano do modelo de movimento
        F = np.eye(5)
        F[0, 2] = np.cos(psi) * dt
        F[0, 3] = -v * np.sin(psi) * dt
        F[1, 2] = np.sin(psi) * dt
        F[1, 3] = v * np.cos(psi) * dt
        F[3, 4] = -dt
        # Ruído de processo (ruído do giro -> psi, do acelerômetro -> v, random walk do bias)
        Q = np.diag([0.0, 0.0, (self.q_a * dt)**2, (self.q_w * dt)**2, (self.q_bg * dt)**2])
        self.P = F @ self.P @ F.T + Q

    def update(self, z):
        H = np.zeros((3, 5))
        H[0, 0] = H[1, 1] = H[2, 2] = 1.0
        y = np.asarray(z) - H @ self.x                 # inovação
        S = H @ self.P @ H.T + self.R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.P = (np.eye(5) - K @ H) @ self.P


# ----------------------------------------------------------- Dados sintéticos
def make_synthetic(T=120.0, dt=0.02, gps_dt=1.0, seed=0):
    rng = np.random.default_rng(seed)
    t = np.arange(0, T, dt)
    v = 10 + 3 * np.sin(2 * np.pi * t / 40)
    a = np.gradient(v, dt)
    w = 0.15 * np.sin(2 * np.pi * t / 30)
    psi = np.cumsum(w) * dt
    px = np.cumsum(v * np.cos(psi)) * dt
    py = np.cumsum(v * np.sin(psi)) * dt
    truth = np.c_[px, py, v, psi]
    imu = np.c_[w + 0.03 + 0.01 * rng.standard_normal(len(t)),      # bias 0.03 rad/s
                a + 0.2 * rng.standard_normal(len(t))]
    idx = np.arange(0, len(t), int(gps_dt / dt))
    gps = np.c_[px[idx] + 3 * rng.standard_normal(len(idx)),
                py[idx] + 3 * rng.standard_normal(len(idx)),
                v[idx] + 0.3 * rng.standard_normal(len(idx))]
    return t, truth, imu, idx, gps


# ----------------------------------------------------------- Dados reais
def load_sensor_logger(folder):
    """Lê CSVs do Sensor Logger ou a versão pública com coordenadas relativas."""
    import pandas as pd

    def read_sensor_csv(name):
        path = Path(folder) / f"{name}.csv"
        if not path.exists():
            path = Path(f"{path}.gz")
        return pd.read_csv(path)

    loc = read_sensor_csv("Location")
    gyr = read_sensor_csv("Gyroscope")
    acc = read_sensor_csv("Accelerometer")
    if {"x_m", "y_m"}.issubset(loc.columns):
        px, py = loc["x_m"].to_numpy(), loc["y_m"].to_numpy()
    elif {"latitude", "longitude"}.issubset(loc.columns):
        lat0, lon0 = loc["latitude"].iloc[0], loc["longitude"].iloc[0]
        R = 6378137.0
        px = np.radians(loc["longitude"] - lon0) * R * np.cos(np.radians(lat0))
        py = np.radians(loc["latitude"] - lat0) * R
    else:
        raise ValueError("Location.csv precisa conter x_m/y_m ou latitude/longitude.")
    gps = np.c_[px, py, loc["speed"]]
    t_gps = loc["seconds_elapsed"].to_numpy()
    # eixo z do giro = yaw com o celular deitado; ajuste conforme a fixação no veículo
    t_imu = gyr["seconds_elapsed"].to_numpy()
    w = gyr["z"].to_numpy()
    a = np.interp(t_imu, acc["seconds_elapsed"], acc["y"])  # eixo longitudinal: ajuste!
    return t_gps, gps, t_imu, np.c_[w, a], loc["bearing"].to_numpy()


# ----------------------------------------------------------- Execução
def run_synthetic(dropout):
    t, truth, imu, idx, gps = make_synthetic()
    dt = t[1] - t[0]
    ekf = EKF([0, 0, gps[0, 2], 0.0, 0.0], np.diag([9, 9, 1, 0.1, 0.01]))
    est = np.zeros((len(t), 5))
    dr = np.zeros((len(t), 2))                         # dead reckoning (só IMU)
    x_dr = np.array([0, 0, gps[0, 2], 0.0])
    gps_map = {i: k for k, i in enumerate(idx)}
    for i in range(len(t)):
        ekf.predict(imu[i, 0], imu[i, 1], dt)
        x_dr = np.array([x_dr[0] + x_dr[2] * np.cos(x_dr[3]) * dt,
                         x_dr[1] + x_dr[2] * np.sin(x_dr[3]) * dt,
                         x_dr[2] + imu[i, 1] * dt, x_dr[3] + imu[i, 0] * dt])
        dr[i] = x_dr[:2]
        if i in gps_map and not (dropout and dropout[0] <= t[i] <= dropout[1]):
            ekf.update(gps[gps_map[i]])
        est[i] = ekf.x

    def rmse(p):
        return np.sqrt(np.mean(np.sum((p - truth[:, :2])**2, axis=1)))
    print(f"RMSE GPS bruto   : {np.sqrt(np.mean(np.sum((gps[:, :2]-truth[idx, :2])**2, axis=1))):.2f} m")
    print(f"RMSE só IMU (DR) : {rmse(dr):.2f} m")
    print(f"RMSE EKF GPS+IMU : {rmse(est[:, :2]):.2f} m")

    fig, ax = plt.subplots(1, 2, figsize=(11, 4.5))
    ax[0].plot(truth[:, 0], truth[:, 1], 'k', label='Verdade')
    ax[0].plot(dr[:, 0], dr[:, 1], 'r:', label='Só IMU')
    ax[0].plot(gps[:, 0], gps[:, 1], '.', ms=3, color='gray', label='GPS')
    ax[0].plot(est[:, 0], est[:, 1], 'b', label='EKF')
    ax[0].set_aspect('equal'); ax[0].legend(); ax[0].set_title('Trajetória (m)')
    err = np.linalg.norm(est[:, :2] - truth[:, :2], axis=1)
    ax[1].plot(t, err); ax[1].set_title('Erro de posição do EKF (m)'); ax[1].set_xlabel('t (s)')
    if dropout:
        ax[1].axvspan(*dropout, color='orange', alpha=0.3, label='Sem GPS'); ax[1].legend()
    plt.tight_layout(); plt.savefig('resultado_ekf.png', dpi=150); plt.show()


def run_real(folder):
    t_gps, gps, t_imu, imu, bearing = load_sensor_logger(folder)
    psi0 = np.radians(90 - bearing[0])                 # bearing (norte, horário) -> psi (leste, anti-horário)
    ekf = EKF([gps[0, 0], gps[0, 1], gps[0, 2], psi0, 0.0], np.diag([9, 9, 1, 0.2, 0.01]))
    est, k = [], 0
    for i in range(1, len(t_imu)):
        dt = t_imu[i] - t_imu[i - 1]
        if dt <= 0:
            continue
        ekf.predict(imu[i, 0], imu[i, 1], dt)
        while k < len(t_gps) and t_gps[k] <= t_imu[i]:
            ekf.update(gps[k]); k += 1
        est.append(ekf.x.copy())
    est = np.array(est)
    plt.plot(gps[:, 0], gps[:, 1], '.', color='gray', label='GPS')
    plt.plot(est[:, 0], est[:, 1], 'b', label='EKF')
    plt.axis('equal'); plt.legend(); plt.savefig('resultado_real.png', dpi=150); plt.show()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--synthetic", action="store_true")
    ap.add_argument("--data", type=str)
    ap.add_argument("--dropout", type=float, nargs=2, default=None)
    args = ap.parse_args()
    if args.data:
        run_real(args.data)
    else:
        run_synthetic(args.dropout)
