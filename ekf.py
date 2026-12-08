"""
EKF GPS + IMU para dados REAIS do Sensor Logger (trajetos de carro).

Uso (na pasta do projeto):
    python ekf_sensor_logger.py dados                       # escolhe sozinho um trecho de 900 s em movimento
    python ekf_sensor_logger.py dados --t0 3000 --dur 900   # trecho escolhido (segundos desde o inicio)
    python ekf_sensor_logger.py dados --no-acc              # ignora o acelerometro (a = 0)

O que o script faz:
  1. Resume a gravacao em blocos de 10 min (ajuda a escolher o trecho).
  2. CALIBRA OS EIXOS do celular: acha qual combinacao dos eixos do giroscopio corresponde
     ao giro do carro (comparando com a taxa de giro do bearing do GPS) e qual combinacao do
     acelerometro corresponde a aceleracao longitudinal (comparando com d(velocidade)/dt do GPS).
  3. Roda o EKF (estado: x, y, v, psi, bias do giroscopio) usando horizontalAccuracy e
     speedAccuracy do GPS como incerteza de cada medida.
  4. Experimento de perda de GPS (janelas de 10, 20 e 30 s) comparando EKF x extrapolacao
     a velocidade constante, usando o GPS retirado como referencia.
  5. Salva resultado_real.png, resultado_dropout.png e metricas_dropout.csv.
"""
import argparse
from pathlib import Path

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

R_T = 6378137.0
CHI2_3GL_95 = 7.81


# ------------------------------------------------------------------ EKF
class EKF:
    def __init__(self, x0, P0, q_w, q_a, q_bg):
        self.x = np.array(x0, dtype=float)
        self.P = np.array(P0, dtype=float)
        self.q_w, self.q_a, self.q_bg = q_w, q_a, q_bg

    def predict(self, w, a, dt):
        px, py, v, psi, bg = self.x
        c, s = np.cos(psi), np.sin(psi)
        F = np.eye(5)
        F[0, 2], F[0, 3] = c * dt, -v * s * dt
        F[1, 2], F[1, 3] = s * dt, v * c * dt
        F[3, 4] = -dt
        self.x = np.array([px + v * c * dt, py + v * s * dt, v + a * dt,
                           psi + (w - bg) * dt, bg])
        self.P = F @ self.P @ F.T
        # ruido branco continuo: a variancia acumulada cresce com q^2 * T (independe da taxa da IMU)
        self.P[2, 2] += self.q_a ** 2 * dt
        self.P[3, 3] += self.q_w ** 2 * dt
        self.P[4, 4] += self.q_bg ** 2 * dt

    def update(self, z, R):
        H = np.zeros((3, 5))
        H[0, 0] = H[1, 1] = H[2, 2] = 1.0
        y = z - H @ self.x
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.P = (np.eye(5) - K @ H) @ self.P
        return float(y @ np.linalg.solve(S, y))          # NIS


# ------------------------------------------------------------------ utilidades
def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def media_janela(t, X, tc, meia=1.0):
    """Media de X (n,k) na janela [tc-meia, tc+meia] para cada instante tc."""
    cs = np.vstack([np.zeros((1, X.shape[1])), np.cumsum(X, axis=0)])
    i0 = np.searchsorted(t, tc - meia, side="left")
    i1 = np.searchsorted(t, tc + meia, side="right")
    n = (i1 - i0).astype(float)
    out = np.full((len(tc), X.shape[1]), np.nan)
    ok = n > 5
    out[ok] = (cs[i1[ok]] - cs[i0[ok]]) / n[ok, None]
    return out


def r2_score(y, yhat):
    ss_res = np.sum((y - yhat) ** 2)
    ss_tot = np.sum((y - y.mean()) ** 2)
    return 1 - ss_res / ss_tot if ss_tot > 0 else np.nan


def resumo_blocos(tg, speed, bearing, bloco=600):
    print("\nResumo por blocos de 10 min (escolha um trecho com curvas e boa velocidade):")
    print(f"{'inicio(s)':>10} {'v media(m/s)':>13} {'parado(%)':>10} {'giro total(graus)':>18}")
    for s in np.arange(tg[0], tg[-1], bloco):
        m = (tg >= s) & (tg < s + bloco)
        if m.sum() < 30:
            continue
        db = np.abs(wrap(np.radians(np.diff(bearing[m])))) * 180 / np.pi
        db = db[db < 60]
        print(f"{s:10.0f} {np.nanmean(speed[m]):13.1f} {100*np.mean(speed[m] < 1):10.1f} {db.sum():18.0f}")


def escolher_trecho(tg, speed, bearing, bacc, dur, passo=60.0):
    """Escolhe a janela de 'dur' s com >=95% do tempo em movimento (v > 3 m/s) e mais curvas
    (o giro total e limitado a 2000 graus para nao favorecer estradas absurdamente sinuosas)."""
    mov = speed > 3.0
    dpsi = np.zeros(len(tg))
    okb = mov[1:] & mov[:-1] & (bacc[1:] < 15) & (bacc[:-1] < 15)
    d = np.abs(wrap(np.radians(np.diff(bearing)))) * 180 / np.pi
    dpsi[1:] = np.where(okb & (d < 60), d, 0.0)
    melhor, melhor_score = None, -1.0
    for s0 in np.arange(tg[0], tg[-1] - dur, passo):
        i0, i1 = np.searchsorted(tg, s0), np.searchsorted(tg, s0 + dur)
        if i1 - i0 < 0.8 * dur:
            continue
        frac = mov[i0:i1].mean()
        score = (1000.0 if frac >= 0.95 else 0.0) + 100 * frac + min(dpsi[i0:i1].sum(), 2000.0) / 20
        if score > melhor_score:
            melhor, melhor_score = s0, score
    return melhor


# ------------------------------------------------------------------ calibracao de eixos
def calibrar_eixos(tg, speed, bearing_deg, bacc, t_imu, gyro, acc):
    """Descobre como o celular esta orientado no carro, usando o GPS como referencia.
    Giroscopio : eixo de guinada = direcao de maior variancia do giroscopio (suavizado em 2 s);
                 escala e sinal vem da regressao contra a taxa de giro do bearing do GPS.
    Acelerometro: acc = c + m_long*a_long + m_lat*a_lat, com a_long = dv/dt e a_lat = v*taxa_de_giro
                 (ambos do GPS). A aceleracao longitudinal usada no filtro sai da pseudo-inversa."""
    n = len(tg)
    psi = wrap(np.radians(90.0 - bearing_deg))

    # ---------- giroscopio (janela de +-1 s)
    i = np.arange(1, n - 1)
    dt2 = tg[i + 1] - tg[i - 1]
    ok = (dt2 > 1.5) & (dt2 < 2.5)
    for j in (-1, 0, 1):
        ok &= (speed[i + j] > 5.0) & (bacc[i + j] < 15.0)
    yaw_gps = wrap(psi[i + 1] - psi[i - 1]) / dt2
    ok &= np.abs(yaw_gps) < 0.5
    G = media_janela(t_imu, gyro, tg[i[ok]], 1.0)
    yg = yaw_gps[ok]
    good = np.all(np.isfinite(G), axis=1)
    G, yg = G[good], yg[good]
    Gc, yc = G - G.mean(0), yg - yg.mean()
    _, _, Vt = np.linalg.svd(Gc, full_matrices=False)
    u1 = Vt[0]
    p = Gc @ u1
    s = float(p @ yc / (p @ p))
    r2_g = r2_score(yc, s * p)
    eixo_g = np.sign(s) * u1

    # ---------- acelerometro (janela de +-2 s)
    h = 2
    ia = np.arange(h, n - h)
    dt4 = tg[ia + h] - tg[ia - h]
    oka = (dt4 > 3.5) & (dt4 < 4.5)
    for j in range(-h, h + 1):
        oka &= (speed[ia + j] > 3.0) & (bacc[ia + j] < 15.0)
    a_long = (speed[ia + h] - speed[ia - h]) / dt4
    a_lat = speed[ia] * wrap(psi[ia + h] - psi[ia - h]) / dt4
    oka &= (np.abs(a_long) < 6) & (np.abs(a_lat) < 8)
    A = media_janela(t_imu, acc, tg[ia[oka]], 2.0)
    X = np.c_[np.ones(oka.sum()), a_long[oka], a_lat[oka]]
    goodA = np.all(np.isfinite(A), axis=1)
    A, X = A[goodA], X[goodA]
    B, *_ = np.linalg.lstsq(X, A, rcond=None)          # B: (3 x 3) linhas = [const, long, lat]
    c_off, m_long, m_lat = B[0], B[1], B[2]
    M = np.c_[m_long, m_lat]                            # (3 x 2)
    r2_a = 1 - np.sum((A - X @ B) ** 2) / np.sum((A - A.mean(0)) ** 2)
    cosang = m_long @ m_lat / (np.linalg.norm(m_long) * np.linalg.norm(m_lat))
    return dict(n_gyr=s * u1, eixo_g=eixo_g, esc_g=abs(s), r2_g=r2_g, n_pts_g=len(yg),
                pinv_long=np.linalg.pinv(M)[0], c_off=c_off, m_long=m_long, m_lat=m_lat,
                norm_long=np.linalg.norm(m_long), norm_lat=np.linalg.norm(m_lat),
                ang=np.degrees(np.arccos(np.clip(cosang, -1, 1))), r2_a=r2_a, n_pts_a=len(A))


# ------------------------------------------------------------------ execucao do filtro
def rodar_filtro(t, w, a, tg, gps, sp, sv, usar, x0, P0, qw, qa, qbg):
    ekf = EKF(x0, P0, qw, qa, qbg)
    n_g = len(tg)
    i0 = np.searchsorted(t, tg[0], side="right")
    hist = np.empty((len(t) - i0, 6))
    prior = np.full((n_g, 2), np.nan)
    nis = np.full(n_g, np.nan)
    t_cur, k, h = tg[0], 1, 0
    for i in range(i0, len(t)):
        while k < n_g and tg[k] <= t[i]:
            dt1 = tg[k] - t_cur
            if dt1 > 0:
                ekf.predict(w[i], a[i], dt1)
                t_cur = tg[k]
            prior[k] = ekf.x[:2]
            if usar[k]:
                R = np.diag([sp[k] ** 2, sp[k] ** 2, sv[k] ** 2])
                nis[k] = ekf.update(gps[k], R)
            k += 1
        dt = t[i] - t_cur
        if dt > 0:
            ekf.predict(w[i], a[i], dt)
            t_cur = t[i]
        hist[h, 0], hist[h, 1:] = t[i], ekf.x
        h += 1
    return dict(hist=hist[:h], prior=prior, nis=nis)


# ------------------------------------------------------------------ experimento de perda de GPS
def experimento_dropout(t, w, a, tg, gps, sp, sv, base, psi_gps, x0, P0, qw, qa, qbg,
                        duracoes=(10, 20, 30), folga=60):
    linhas = []
    for L in duracoes:
        usar = base.copy()
        jan = np.full(len(tg), -1)
        starts = np.arange(tg[0] + folga, tg[-1] - L, L + folga)
        for j, s in enumerate(starts):
            m = (tg >= s) & (tg < s + L)
            usar[m] = False
            jan[m] = j
        res = rodar_filtro(t, w, a, tg, gps, sp, sv, usar, x0, P0, qw, qa, qbg)
        e_fim_ekf, e_fim_cv, e_all_ekf, e_all_cv = [], [], [], []
        for j in range(len(starts)):
            ep = np.where((jan == j) & base)[0]
            ref = np.where((tg < starts[j]) & usar)[0]
            if len(ep) == 0 or len(ref) == 0 or not np.isfinite(psi_gps[ref[-1]]):
                continue
            r = ref[-1]
            for e in ep:
                d = tg[e] - tg[r]
                cv = gps[r, :2] + gps[r, 2] * d * np.array([np.cos(psi_gps[r]), np.sin(psi_gps[r])])
                e_all_ekf.append(np.linalg.norm(res["prior"][e] - gps[e, :2]))
                e_all_cv.append(np.linalg.norm(cv - gps[e, :2]))
            e_fim_ekf.append(e_all_ekf[-1])
            e_fim_cv.append(e_all_cv[-1])
        if not e_fim_ekf:
            continue
        rm = lambda v: float(np.sqrt(np.mean(np.square(v))))
        linhas.append(dict(janela_s=L, n_janelas=len(e_fim_ekf),
                           ekf_fim_medio=np.mean(e_fim_ekf), ekf_fim_p95=np.percentile(e_fim_ekf, 95),
                           cv_fim_medio=np.mean(e_fim_cv), cv_fim_p95=np.percentile(e_fim_cv, 95),
                           ekf_rmse=rm(e_all_ekf), cv_rmse=rm(e_all_cv)))
    return pd.DataFrame(linhas)


# ------------------------------------------------------------------ principal
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("pasta")
    ap.add_argument("--t0", type=float, default=None, help="inicio do trecho (s)")
    ap.add_argument("--dur", type=float, default=900.0, help="duracao do trecho (s)")
    ap.add_argument("--no-acc", action="store_true", help="ignora o acelerometro")
    ap.add_argument("--force-acc", action="store_true", help="usa o acelerometro mesmo com calibracao duvidosa")
    ap.add_argument("--amax", type=float, default=4.0, help="limite |a| (m/s^2) aplicado ao acelerometro")
    ap.add_argument("--qw", type=float, default=0.02)
    ap.add_argument("--qa", type=float, default=0.5)
    ap.add_argument("--qbg", type=float, default=1e-4)
    ap.add_argument("--rscale", type=float, default=1.0, help="multiplica as incertezas do GPS")
    ap.add_argument("--gate", type=float, default=25.0, help="descarta GPS com horizontalAccuracy maior (m)")
    ap.add_argument("--noshow", action="store_true")
    args = ap.parse_args()

    def read_sensor_csv(name):
        path = Path(args.pasta) / f"{name}.csv"
        if not path.exists():
            path = Path(f"{path}.gz")
        return pd.read_csv(path)

    loc = read_sensor_csv("Location")
    gyr = read_sensor_csv("Gyroscope")
    acc = read_sensor_csv("Accelerometer")
    if {"x_m", "y_m"}.issubset(loc.columns):
        position_columns = ["x_m", "y_m"]
    elif {"latitude", "longitude"}.issubset(loc.columns):
        position_columns = ["latitude", "longitude"]
    else:
        raise ValueError("Location.csv precisa conter x_m/y_m ou latitude/longitude.")
    loc = loc.dropna(subset=[*position_columns, "speed", "bearing"]).sort_values("seconds_elapsed")
    loc = loc.drop_duplicates("seconds_elapsed")
    gyr = gyr.sort_values("seconds_elapsed")
    acc = acc.sort_values("seconds_elapsed")

    tg_all = loc["seconds_elapsed"].to_numpy()
    resumo_blocos(tg_all, loc["speed"].to_numpy(), loc["bearing"].to_numpy())

    # ---- escolha do trecho
    if args.t0 is None:
        args.t0 = escolher_trecho(tg_all, loc["speed"].to_numpy(), loc["bearing"].to_numpy(),
                                  loc["bearingAccuracy"].to_numpy(), args.dur)
        if args.t0 is None:
            raise SystemExit("Nao achei janela adequada; use --t0 e/ou reduza --dur.")
        print(f"\nTrecho escolhido automaticamente: --t0 {args.t0:.0f} (use --t0 para escolher outro)")
    sel = (loc["seconds_elapsed"] >= args.t0) & (loc["seconds_elapsed"] <= args.t0 + args.dur)
    seg = loc[sel].reset_index(drop=True)
    start_ok = np.where((seg["speed"] > 2) & (seg["bearingAccuracy"] < 20) &
                        (seg["horizontalAccuracy"] <= args.gate))[0]
    if len(start_ok) == 0:
        raise SystemExit("Nenhum ponto de GPS em movimento no trecho escolhido. Troque --t0.")
    seg = seg.iloc[start_ok[0]:].reset_index(drop=True)
    tg = seg["seconds_elapsed"].to_numpy()
    print(f"\nTrecho: {tg[0]:.0f} s a {tg[-1]:.0f} s ({tg[-1]-tg[0]:.0f} s, {len(tg)} pontos de GPS)")

    if {"x_m", "y_m"}.issubset(seg.columns):
        px, py = seg["x_m"].to_numpy(), seg["y_m"].to_numpy()
    else:
        lat0, lon0 = seg["latitude"].iloc[0], seg["longitude"].iloc[0]
        px = np.radians(seg["longitude"].to_numpy() - lon0) * R_T * np.cos(np.radians(lat0))
        py = np.radians(seg["latitude"].to_numpy() - lat0) * R_T
    speed = seg["speed"].to_numpy()
    gps = np.c_[px, py, speed]
    bearing = seg["bearing"].to_numpy()
    bacc = seg["bearingAccuracy"].to_numpy()
    psi_gps = np.where(bacc < 20, np.radians(90.0 - bearing), np.nan)
    sp = np.maximum(seg["horizontalAccuracy"].to_numpy(), 1.0) * args.rscale
    sv = np.maximum(seg["speedAccuracy"].to_numpy(), 0.3) * args.rscale
    base = (seg["horizontalAccuracy"].to_numpy() <= args.gate)
    print(f"Pontos de GPS descartados (horizontalAccuracy > {args.gate:.0f} m): {int((~base).sum())}")
    print(f"Maior velocidade no trecho: {speed.max():.1f} m/s ({speed.max()*3.6:.0f} km/h)")

    # ---- IMU do trecho (margem de 3 s)
    tg_i = gyr["seconds_elapsed"].to_numpy()
    m = (tg_i >= tg[0] - 3) & (tg_i <= tg[-1] + 3)
    t_imu = tg_i[m]
    gyro = gyr.loc[m, ["x", "y", "z"]].to_numpy()
    ta = acc["seconds_elapsed"].to_numpy()
    accel = np.column_stack([np.interp(t_imu, ta, acc[c].to_numpy()) for c in ("x", "y", "z")])

    # ---- calibracao dos eixos
    cal = calibrar_eixos(tg, speed, bearing, bacc, t_imu, gyro, accel)
    print("\n=== Calibracao dos eixos do celular (x, y, z do aparelho) ===")
    print(f"Giroscopio  : eixo de guinada = {np.round(cal['eixo_g'], 3)} | escala = {cal['esc_g']:.2f} "
          f"(ideal ~1) | R2 = {cal['r2_g']:.2f} | {cal['n_pts_g']} pontos")
    print(f"Acelerometro: direcao longitudinal = {np.round(cal['m_long'] / cal['norm_long'], 3)} "
          f"(|m|={cal['norm_long']:.2f}), lateral = {np.round(cal['m_lat'] / cal['norm_lat'], 3)} "
          f"(|m|={cal['norm_lat']:.2f})")
    print(f"              angulo entre as duas = {cal['ang']:.0f} graus (ideal ~90) | "
          f"R2 = {cal['r2_a']:.2f} | {cal['n_pts_a']} pontos")
    if cal["r2_g"] < 0.5:
        print("AVISO: ajuste do giroscopio fraco. Escolha um trecho com mais curvas (veja o resumo) ou "
              "verifique se o celular se mexeu durante a gravacao.")
    if not 0.7 < cal["esc_g"] < 1.3:
        print("AVISO: escala do giroscopio longe de 1 (se ~57, a unidade esta em graus/s).")
    usar_acc = not args.no_acc
    esc = (cal["norm_long"] + cal["norm_lat"]) / 2
    razao = cal["norm_long"] / cal["norm_lat"]
    esc_ms2 = 0.7 < esc < 1.3                 # acelerometro em m/s2
    esc_g = 0.07 < esc < 0.14                 # acelerometro em g (1/9,81 = 0,102)
    acc_ok = (esc_ms2 or esc_g) and 0.7 < razao < 1.4 and 70 < cal["ang"] < 110 and cal["r2_a"] > 0.2
    if usar_acc and acc_ok and esc_g:
        print("Nota: o acelerometro parece estar em g; a escala e corrigida automaticamente.")
    if usar_acc and not acc_ok and not args.force_acc:
        print("AVISO: calibracao do acelerometro duvidosa (escala, angulo ou R2 fora do esperado). "
              "Acelerometro DESATIVADO automaticamente (a = 0). Escolha um trecho em movimento "
              "constante (veja o resumo) ou use --force-acc para forcar.")
        usar_acc = False

    w = gyro @ cal["n_gyr"]
    a = ((accel - cal["c_off"]) @ cal["pinv_long"]) if usar_acc else np.zeros(len(t_imu))
    a = np.clip(a, -args.amax, args.amax)

    # ---- filtro (rodada principal)
    x0 = [px[0], py[0], speed[0], psi_gps[0], 0.0]
    P0 = np.diag([sp[0] ** 2, sp[0] ** 2, sv[0] ** 2, 0.1 ** 2, 0.02 ** 2])
    res = rodar_filtro(t_imu, w, a, tg, gps, sp, sv, base, x0, P0, args.qw, args.qa, args.qbg)
    hist, nis = res["hist"], res["nis"]
    nis_ok = nis[np.isfinite(nis)]
    print("\n=== EKF (rodada principal) ===")
    print(f"NIS: {100*np.mean(nis_ok <= CHI2_3GL_95):.0f}% das atualizacoes abaixo de {CHI2_3GL_95} "
          f"(esperado ~95%); NIS medio = {nis_ok.mean():.2f} (esperado ~3)")
    print(f"Bias final do giroscopio estimado: {hist[-1, 5]:.4f} rad/s")

    # ---- experimento de perda de GPS
    print("\nRodando experimento de perda de GPS (3 rodadas)...")
    df = experimento_dropout(t_imu, w, a, tg, gps, sp, sv, base, psi_gps, x0, P0,
                             args.qw, args.qa, args.qbg)
    pd.set_option("display.float_format", lambda v: f"{v:.2f}")
    print("\n=== Erro de posicao (m) com GPS removido; referencia = GPS retirado ===")
    print("fim = erro no ultimo ponto da janela; cv = extrapolacao a velocidade constante (sem IMU)")
    print(df.to_string(index=False))
    df.to_csv("metricas_dropout.csv", index=False)

    # ---- graficos
    th = hist[:, 0] - tg[0]
    fig, ax = plt.subplots(2, 2, figsize=(12, 9))
    ax[0, 0].plot(px / 1000, py / 1000, '.', ms=2, color='gray', label='GPS')
    ax[0, 0].plot(hist[:, 1] / 1000, hist[:, 2] / 1000, 'b', lw=1, label='EKF')
    ax[0, 0].set_aspect('equal'); ax[0, 0].legend(); ax[0, 0].set_title('Trajetoria (km)')
    ax[0, 1].plot(tg - tg[0], speed, '.', ms=2, color='gray', label='GPS')
    ax[0, 1].plot(th, hist[:, 3], 'b', lw=0.8, label='EKF')
    ax[0, 1].set_title('Velocidade (m/s)'); ax[0, 1].legend(); ax[0, 1].set_xlabel('t (s)')
    ax[1, 0].plot(th, hist[:, 5]); ax[1, 0].set_title('Bias estimado do giroscopio (rad/s)')
    ax[1, 0].set_xlabel('t (s)')
    ax[1, 1].plot(tg[np.isfinite(nis)] - tg[0], nis_ok, '.', ms=3)
    ax[1, 1].axhline(CHI2_3GL_95, color='r', ls='--', label='limite 95%')
    ax[1, 1].set_title('NIS'); ax[1, 1].set_xlabel('t (s)'); ax[1, 1].legend()
    plt.tight_layout(); plt.savefig('resultado_real.png', dpi=150)

    if len(df):
        fig2, ax2 = plt.subplots(figsize=(6.5, 4.2))
        xs = np.arange(len(df)); wd = 0.38
        ax2.bar(xs - wd / 2, df["ekf_fim_medio"], wd, label='EKF GPS+IMU')
        ax2.bar(xs + wd / 2, df["cv_fim_medio"], wd, label='Velocidade constante (sem IMU)')
        ax2.set_xticks(xs); ax2.set_xticklabels([f"{int(v)} s" for v in df["janela_s"]])
        ax2.set_ylabel('Erro no fim da janela (m)'); ax2.set_xlabel('Duracao da perda de GPS')
        ax2.legend(); plt.tight_layout(); plt.savefig('resultado_dropout.png', dpi=150)
    if not args.noshow:
        plt.show()


if __name__ == "__main__":
    main()