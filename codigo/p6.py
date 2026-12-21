# Asignatura: Robotica Movil                                        #
# Localización AMCL (Montecarlo adaptativo) con láser y odometría   #
# Creador: Cristina Homobono Fernández                              #
# Fecha: 21/12/2026                                                 #

# ---------------- Imports ----------------
import math
import time
import traceback
import numpy as np
import functools
import HAL
import WebGUI
import Frequency

print = functools.partial(print, flush=True)

# ---------------- Parámetros ----------------
MAP_URL = '/resources/exercises/montecarlo_laser_loc/images/mapgrannyannie.png'

FREE_THRESHOLD = 200

N_MAX = 2000                # partículas cuando está perdido
N_MIN = 300                 # partículas cuando está localizado

N_INIT = N_MAX

N_BEAMS = 30                # los rayos del láser que se usan

RAY_STEP = 0.05             # paso del ray casting
DEFAULT_MAX_RANGE = 10.0    # alcance máximo si el láser no lo indica

# ---------------- Modelo de observación ----------------
SIGMA_HIT = 0.25                          # desviación típica del acierto
Z_HIT, Z_SHORT, Z_RAND = 0.65, 0.20, 0.15 # gaussiana, lectura corta y uniforme
TEMPER = 0.10

# ---------------- Modelo de movimiento ----------------
A1, A2, A3, A4 = 0.05, 0.05, 0.03, 0.03   #A1 y A2 afectan a los giros, A3 y A4 al avance
MIN_MOVE, MIN_TURN = 0.02, 0.02

# ---------------- KLD-sampling ----------------
KLD_EPS, KLD_Z = 0.05, 2.326
BIN_XY, BIN_TH = 0.5, math.radians(10)  # tamaño de las celdas para contar la dispersión

# ---------------- Degeneración ----------------
LOST_LOGP = math.log(0.12)  # log-prob media por rayo de la mejor partícula: por debajo, ajuste malo
LOST_ITERS = 4              # iteraciones seguidas para declarar degeneración
GOOD_LOGP = math.log(0.50)
SHRINK = 0.7                # N puede bajar como mucho un 30 % por remuestreo
RESAMPLE_NEFF = 0.5         # remuestrea solo si Neff < 50 % de N
RANDOM_FRACTION = 0.02      # partículas aleatorias inyectadas si la nube está compacta

# ---------------- Reinicio tras degeneración ----------------
RESET_SIGMA_XY = 0.5        # dispersión alrededor de la última estimación
RESET_SIGMA_TH = 0.4        # dispersión del ángulo
RESET_GLOBAL = 0.2          # fracción de partículas repartidas por todo el mapa

# ---------------- Inicialización ----------------
INIT_MODE = 'tracking'
N_TRACK = 500
INIT_SIGMA_XY = 0.3         # dispersión inicial en posición
INIT_SIGMA_TH = 0.2         # dispersión inicial en ángulo

# ---------------- Ejecución y visualización ----------------
MAX_SHOWN = 400             # máximo de partículas dibujadas por iteración
WANDER = True               # el robot se mueve solo para poder localizarse
RATE_HZ = 10
DIAGNOSTIC = True


# ---------------- Funciones auxiliares ----------------
def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi      # deja el ángulo en [-pi, pi)


def circ_mean(angles, w=None):
    # media de ángulos para evitar el salto en ±pi
    return math.atan2(np.average(np.sin(angles), weights=w),
                      np.average(np.cos(angles), weights=w))


# ---------------- Mapa ----------------
class MapModel:
    # mapa de ocupación + transformación afín mundo y píxel

    def __init__(self):
        img = None
        for _ in range(50):
            try:
                img = WebGUI.getMap(MAP_URL)
            except Exception as e:
                print("[AMCL] getMap fallo:", e)
            if img is not None and np.asarray(img).ndim == 3:
                break
            time.sleep(0.2)
        if img is None:
            raise RuntimeError("No se pudo cargar el mapa: " + MAP_URL)
        print("[AMCL] mapa cargado, shape =", np.asarray(img).shape)
        arr = np.asarray(img).astype(float)
        gray = arr[:, :, :3].mean(axis=2)
        if gray.max() <= 1.5:
            gray = gray * 255.0
        print("[AMCL] gris: min=%.1f max=%.1f media=%.1f"
              % (gray.min(), gray.max(), gray.mean()))
        thr = FREE_THRESHOLD
        if (gray > thr).mean() < 0.02:
            hist, edges = np.histogram(gray, bins=256, range=(0, 256))
            p = hist / hist.sum()                  # probabilidad de cada nivel de gris
            omega = np.cumsum(p)
            mu = np.cumsum(p * np.arange(256))
            sb = (mu[-1] * omega - mu) ** 2 / (omega * (1 - omega) + 1e-12)  # varianza entre clases
            thr = float(np.argmax(sb))             # umbral que mejor separa libre y ocupado
            print("[AMCL] umbral automatico (Otsu) = %.0f" % thr)
        self.free = gray > thr
        if arr.shape[2] == 4:                      # los píxeles transparentes no son libres
            self.free &= arr[:, :, 3] > 0
        print("[AMCL] celdas libres: %.1f %%" % (100.0 * self.free.mean()))
        if self.free.sum() == 0:
            raise RuntimeError("El mapa no tiene celdas libres; revisa umbral/formato")
        self.h, self.w = self.free.shape
        self._calibrate()

    @staticmethod
    def _xy(p):
        if isinstance(p, dict):
            return float(p['x']), float(p['y'])
        if hasattr(p, 'x') and hasattr(p, 'y'):
            return float(p.x), float(p.y)
        return float(p[0]), float(p[1])

    def _calibrate(self):
        # Aqui calibramos obteniendo la transformación [col,fila] = M @ [x,y] + b con 3 llamadas a poseToMap
        o = self._xy(WebGUI.poseToMap(0.0, 0.0, 0.0))
        ex = self._xy(WebGUI.poseToMap(1.0, 0.0, 0.0))
        ey = self._xy(WebGUI.poseToMap(0.0, 1.0, 0.0))

        self.b = np.array([o[1], o[0]])
        self.M = np.array([[ex[1] - o[1], ey[1] - o[1]],
                           [ex[0] - o[0], ey[0] - o[0]]])
        self.Minv = np.linalg.inv(self.M)                # inversa: de píxel a mundo
        self.res = 1.0 / math.sqrt(abs(np.linalg.det(self.M)))

        free_px = np.argwhere(self.free)
        self.free_px = free_px
        print("[AMCL] mapa %dx%d, %.4f m/pixel" % (self.w, self.h, self.res))

    def world_to_pix(self, x, y):
        c = self.b[0] + self.M[0, 0] * x + self.M[0, 1] * y
        r = self.b[1] + self.M[1, 0] * x + self.M[1, 1] * y
        return c, r

    def pix_to_world(self, c, r):
        dc, dr = c - self.b[0], r - self.b[1]
        return (self.Minv[0, 0] * dc + self.Minv[0, 1] * dr,
                self.Minv[1, 0] * dc + self.Minv[1, 1] * dr)

    def is_free(self, c, r):
        ci, ri = np.floor(c).astype(int), np.floor(r).astype(int)
        ok = (ci >= 0) & (ci < self.w) & (ri >= 0) & (ri < self.h)   # dentro de la imagen
        out = np.zeros(ci.shape, dtype=bool)                         # fuera del mapa = ocupado
        out[ok] = self.free[ri[ok], ci[ok]]
        return out

    def random_poses(self, n):
        idx = np.random.randint(0, len(self.free_px), n)   # elige n celdas libres al azar
        r = self.free_px[idx, 0] + np.random.rand(n)       # posición aleatoria dentro de la celda
        c = self.free_px[idx, 1] + np.random.rand(n)
        x, y = self.pix_to_world(c, r)
        return np.column_stack([x, y, np.random.uniform(-np.pi, np.pi, n)])  # orientación aleatoria

    def raycast(self, poses, rel_angles, max_range):
        # es la ejecucion de un láser teórico donde vemos la distancia a la primera celda no libre, para cada partícula (N) y cada rayo (K). Devuelviendo asi una matriz (N, K)
        N, K = len(poses), len(rel_angles)
        ang = poses[:, 2:3] + rel_angles[None, :]                  # ángulo de cada rayo (N,K)
        dx, dy = np.cos(ang) * RAY_STEP, np.sin(ang) * RAY_STEP    # incremento en metros
        dc = self.M[0, 0] * dx + self.M[0, 1] * dy                 # incremento en píxeles
        dr = self.M[1, 0] * dx + self.M[1, 1] * dy
        c0, r0 = self.world_to_pix(poses[:, 0], poses[:, 1])       # origen de los rayos
        c = np.repeat(c0[:, None], K, axis=1)
        r = np.repeat(r0[:, None], K, axis=1)
        rng = np.full((N, K), max_range)                 # si no choca, alcance máximo
        active = np.ones((N, K), dtype=bool)             # rayos que aún no han chocado
        for s in range(1, int(max_range / RAY_STEP) + 1):
            c += dc                                      # avanza todos los rayos un paso
            r += dr
            hit = active & ~self.is_free(c, r)           # rayos que chocan en este paso
            rng[hit] = s * RAY_STEP
            active &= ~hit
            if not active.any():                         # todos han chocado
                break
        return rng


# ---------------- Modelo de movimiento ----------------
def motion_update(parts, odom_prev, odom_now):
    # aplica a cada partícula el movimiento medido por la odometría
    # con ruido proporcional
    dx, dy = odom_now[0] - odom_prev[0], odom_now[1] - odom_prev[1]
    trans = math.hypot(dx, dy)
    rot1 = wrap(math.atan2(dy, dx) - odom_prev[2]) if trans > 0.01 else 0.0
    if abs(rot1) > math.pi / 2:
        rot1 = wrap(rot1 - math.pi)
        trans = -trans
    rot2 = wrap(odom_now[2] - odom_prev[2] - rot1)                    # giro final
    n = len(parts)
    # a cada componente se le resta un ruido distinto por partícula
    r1 = rot1 - np.random.normal(0, math.sqrt(A1 * rot1**2 + A2 * trans**2) + 1e-3, n)
    t = trans - np.random.normal(0, math.sqrt(A3 * trans**2 + A4 * (rot1**2 + rot2**2)) + 1e-3, n)
    r2 = rot2 - np.random.normal(0, math.sqrt(A1 * rot2**2 + A2 * trans**2) + 1e-3, n)
    parts[:, 0] += t * np.cos(parts[:, 2] + r1)     # nueva x
    parts[:, 1] += t * np.sin(parts[:, 2] + r1)     # nueva y
    parts[:, 2] = wrap(parts[:, 2] + r1 + r2)       # nuevo ángulo
    return parts


def motion_delta(pose, odom_prev, odom_now):
    # aplica a una sola pose el movimiento de la odometría, sin ruido
    dx, dy = odom_now[0] - odom_prev[0], odom_now[1] - odom_prev[1]
    turn = pose[2] - odom_prev[2]          # giro entre el marco de la odometría y el del mapa
    return (pose[0] + dx * math.cos(turn) - dy * math.sin(turn),
            pose[1] + dx * math.sin(turn) + dy * math.cos(turn),
            wrap(pose[2] + odom_now[2] - odom_prev[2]))


# ---------------- Modelo de observación ----------------
def sensor_update(parts, mp, rel_angles, z, max_range):
    #comparamos el laser real z (K) con el láser teórico de cada partícula. Esto devuelve los pesos normalizados y la mejor log-prob media por rayo.
    #Hago una mezcla por rayo de acierto (gaussiana) + corto (obstáculos que no están en el mapa) + uniforme.
    z_exp = mp.raycast(parts, rel_angles, max_range)          # láser esperado (N,K)
    zz = z[None, :]                                           # láser real (1,K)
    gauss = (np.exp(-0.5 * ((z_exp - zz) / SIGMA_HIT) ** 2)
             / (SIGMA_HIT * math.sqrt(2 * math.pi)))          # probabilidad de acierto
    short = (zz < z_exp) / np.maximum(z_exp, 0.2)             # uniforme en [0, z_exp]
    p = Z_HIT * gauss + Z_SHORT * short + Z_RAND / max_range  # mezcla de los tres casos
    logp = np.log(p).sum(axis=1)                              # suma de logaritmos por partícula
    c, r = mp.world_to_pix(parts[:, 0], parts[:, 1])
    logp[~mp.is_free(c, r)] = -1e9                            # partículas dentro de una pared
    best = logp.max() / len(z)                                # ajuste de la mejor partícula
    w = np.exp(TEMPER * (logp - logp.max()))                  # pesos suavizados
    s = w.sum()
    return (w / s if s > 0 and np.isfinite(s) else None), best


# ---------------- Remuestreo ----------------
def roulette(weights, n):
    # algoritmo de la ruleta: cada partícula ocupa un sector proporcional a su peso
    wheel = np.cumsum(weights)                        # sectores acumulados
    wheel /= wheel[-1]
    idx = np.searchsorted(wheel, np.random.rand(n))   # n "bolas" aleatorias
    return np.minimum(idx, len(weights) - 1)          # índices de las elegidas


def kld_size(parts):
    # tamaño de población KLD: crece con el número de celdas (x, y, theta)
    # ocupadas si la población esta dispersa o perdida generamos muchas partículas
    bins = np.floor(np.column_stack([parts[:, 0] / BIN_XY, parts[:, 1] / BIN_XY,
                                     parts[:, 2] / BIN_TH])).astype(int)
    k = len(np.unique(bins, axis=0))                  # celdas ocupadas
    if k <= 1:
        return N_MIN
    a = 2.0 / (9.0 * (k - 1))
    n = (k - 1) / (2 * KLD_EPS) * (1 - a + math.sqrt(a) * KLD_Z) ** 3   # fórmula KLD
    return int(np.clip(n, N_MIN, N_MAX))


def converged(parts):
    return parts[:, 0].std() < 0.6 and parts[:, 1].std() < 0.6


# ---------------- Estimación y reinicio ----------------
def estimate_pose(parts, ref, w=None):
    # media (ponderada) de las partículas a menos de 1 m de la de mayor peso;
    # así no se mezclan grupos distintos cuando la población es multimodal
    near = np.hypot(parts[:, 0] - ref[0], parts[:, 1] - ref[1]) < 1.0
    if near.sum() < 3:
        near = np.ones(len(parts), dtype=bool)
    sel = parts[near]
    ww = None if w is None else w[near] + 1e-12
    return (np.average(sel[:, 0], weights=ww), np.average(sel[:, 1], weights=ww),
            circ_mean(sel[:, 2], ww))


def reset_particles(mp, est):
    # reinicio de las particulas: casi todas cerca de la última estimación y una parte por todo el mapa, por si la estimación estaba muy equivocada
    parts = np.column_stack([
        est[0] + np.random.normal(0, RESET_SIGMA_XY, N_MAX),
        est[1] + np.random.normal(0, RESET_SIGMA_XY, N_MAX),
        wrap(est[2] + np.random.normal(0, RESET_SIGMA_TH, N_MAX))])
    n_glob = int(RESET_GLOBAL * N_MAX)
    parts[:n_glob] = mp.random_poses(n_glob)
    return parts


# ---------------- Arranque ----------------
freq = Frequency
print("[AMCL] arrancando...")
HAL.setV(0.3)

HAL.setW(0.0)
mp = MapModel()
print("[AMCL] mapa y calibracion listos")

# geometría del láser: índice 0 = derecha del robot, 90 = frente
ld = HAL.getLaserData()
t0, last = time.time(), 0.0
while len(ld.values) == 0:          # espera a que lleguen datos del láser
    if time.time() - last > 2.0:    # avisa cada 2 segundos
        print("[AMCL] esperando datos del laser (%.0f s)... "
              "Comprueba que la simulacion NO esta en pausa (Gazebo debe marcar RTF > 0 %%)"
              % (time.time() - t0))
        last = time.time()
    time.sleep(0.1)
    ld = HAL.getLaserData()
print("[AMCL] laser: %d valores" % len(ld.values))
MAX_RANGE = float(getattr(ld, 'maxRange', DEFAULT_MAX_RANGE) or DEFAULT_MAX_RANGE)
beam_idx = np.linspace(0, 179, N_BEAMS).astype(int)    # 30 rayos repartidos por los 180
rel_angles = np.radians(beam_idx - 90)                 # ángulo de cada rayo respecto al frente

# ---------------- Población inicial ----------------
est = (0.0, 0.0, 0.0)
if INIT_MODE == 'tracking':
    t_init = HAL.getPose3d()
    particles = np.column_stack([
        t_init.x + np.random.normal(0, INIT_SIGMA_XY, N_TRACK),
        t_init.y + np.random.normal(0, INIT_SIGMA_XY, N_TRACK),
        wrap(t_init.yaw + np.random.normal(0, INIT_SIGMA_TH, N_TRACK))])
    est = (t_init.x, t_init.y, t_init.yaw)
    print("[AMCL] modo seguimiento: particulas alrededor de (%.2f, %.2f, %.1f deg)"
          % (t_init.x, t_init.y, math.degrees(t_init.yaw)))
else:
    particles = mp.random_poses(N_INIT)             # localización global
W = np.full(len(particles), 1.0 / len(particles))   # pesos acumulados
odom0 = HAL.getOdom()
odom_prev = (odom0.x, odom0.y, odom0.yaw)           # última odometría usada
lost_count = 0
first = True
it = 0
_s0 = particles[:MAX_SHOWN]
WebGUI.showParticles(np.column_stack([_s0, np.full(len(_s0), 1.0 / len(particles))]).tolist())
WebGUI.showPosition(est[0], est[1], est[2])
print("[AMCL] entrando en el bucle")


# ---------------- Exploración (movimiento del robot) ----------------
# tabla de estados para la memoria del movimiento: estado, cuándo empezó, sentido de giro y punto de referencia
_w = {'state': 'forward', 't_state': time.time(), 'dir': 1.0,
      'ref_t': time.time(), 'ref_xy': None}


def _set_state(st, d=None):
    _w['state'] = st
    _w['t_state'] = time.time()
    if d is not None:
        _w['dir'] = d               # 1.0 = izquierda, -1.0 = derecha


def wander():
    # exploración reactiva con memoria: primero avanzar, luego girar comprometido despues 
    # escapar (marcha atrás + giro) si detecta que no progresa
    raw = np.array(HAL.getLaserData().values, dtype=float)
    if len(raw) < 180:
        return
    a = np.nan_to_num(raw, nan=MAX_RANGE, posinf=MAX_RANGE)
    a[a < 0.05] = MAX_RANGE                      # lecturas inválidas o 0
    a = np.clip(a, 0, MAX_RANGE)
    front = a[70:111].min()                      # obstáculo más cercano delante
    left = a[110:165].min()                      # índice alto = izquierda
    right = a[15:70].min()                       # índice bajo = derecha
    now = time.time()
    odom = HAL.getOdom()
    xy = (odom.x, odom.y)

    # detección de atasco: cada 3 s comprueba que ha avanzado algo
    if _w['ref_xy'] is None:
        _w['ref_xy'], _w['ref_t'] = xy, now
    elif now - _w['ref_t'] > 3.0:
        moved = math.hypot(xy[0] - _w['ref_xy'][0], xy[1] - _w['ref_xy'][1])
        if moved < 0.08 and _w['state'] != 'escape':
            _set_state('escape', 1.0 if np.random.rand() < 0.5 else -1.0)
        _w['ref_xy'], _w['ref_t'] = xy, now

    st, dt = _w['state'], now - _w['t_state']
    if st == 'escape':
        if dt < 1.2:
            HAL.setV(-0.2); HAL.setW(0.0)
        elif dt < 2.8:
            HAL.setV(0.0); HAL.setW(1.0 * _w['dir'])
        else:
            _set_state('forward')
    elif st == 'turn':
        HAL.setV(0.0); HAL.setW(0.9 * _w['dir'])
        if front > 1.2:
            _set_state('forward')
        elif dt > 6.0:
            _set_state('escape', -_w['dir'])
    else:
        if front < 0.6:                          # obstáculo: gira hacia el lado más despejado
            d = 1.0 if a[110:180].mean() > a[0:70].mean() else -1.0
            _set_state('turn', d)
            HAL.setV(0.0); HAL.setW(0.9 * d)
        else:
            HAL.setV(float(np.clip(0.15 + 0.2 * (front - 0.6), 0.15, 0.35)))
            w = 0.6 * (min(left, 1.5) - min(right, 1.5))
            HAL.setW(float(np.clip(w, -0.6, 0.6)))


# ---------------- Bucle principal ----------------
while True:
    try:
        if WANDER:
            wander()

        odom = HAL.getOdom()
        odom_now = (odom.x, odom.y, odom.yaw)
        moved = (math.hypot(odom_now[0] - odom_prev[0], odom_now[1] - odom_prev[1]) > MIN_MOVE
                 or abs(wrap(odom_now[2] - odom_prev[2])) > MIN_TURN)

        laser = HAL.getLaserData()
        z = None
        if len(laser.values) > 0 and (moved or first or lost_count > 0):
            raw = np.array(laser.values, dtype=float)
            # limpia las lecturas y se queda con los rayos elegidos
            z = np.clip(np.nan_to_num(raw, nan=MAX_RANGE, posinf=MAX_RANGE), 0.0, MAX_RANGE)[beam_idx]

            # 1) Movimiento
            if moved:
                particles = motion_update(particles, odom_prev, odom_now)
                est = tuple(motion_delta(est, odom_prev, odom_now))
                odom_prev = odom_now

            # 2) Observación: los pesos se ACUMULAN entre iteraciones (haciendo uso de la fusión bayesiana)
            lik, best_logp = sensor_update(particles, mp, rel_angles, z, MAX_RANGE)
            if lik is not None:
                Wn = W * lik
                if not (np.isfinite(Wn.sum()) and Wn.sum() > 1e-300):
                    Wn = lik.copy()         # si el acumulado falla, se usa solo la observación
                W = Wn / Wn.sum()

            # 3) Degeneració: reinicio con población máxima
            lost_count = lost_count + 1 if (lik is None or best_logp < LOST_LOGP) else 0
            if lik is None or lost_count >= LOST_ITERS:
                particles = reset_particles(mp, est)
                W = np.full(N_MAX, 1.0 / N_MAX)
                lost_count = 0
                print("[AMCL] poblacion degenerada: reinicio (%d particulas)" % N_MAX)
            else:
                ref = particles[np.argmax(W)]       # partícula de mayor peso
                n_cur = len(particles)
                neff = 1.0 / np.sum(W ** 2)         # número efectivo de partículas

                # 4) Remuestreo solo cuando hace falta, con N adaptativo (KLD)
                if neff < RESAMPLE_NEFF * n_cur:
                    new = particles[roulette(W, n_cur)]
                    n_target = kld_size(new)
                    conv = converged(new)
                    if best_logp < GOOD_LOGP or not conv:
                        n_target = max(n_target, n_cur)
                    else:
                        n_target = max(n_target, int(SHRINK * n_cur))
                    n_target = min(n_target, N_MAX)
                    if n_target < n_cur:
                        new = new[:n_target]
                    elif n_target > n_cur:
                        extra = particles[roulette(W, n_target - n_cur)]
                        new = np.vstack([new, extra])

                    n_rand = int((RANDOM_FRACTION if conv else 0.10) * len(new))
                    if n_rand > 0:
                        new[:n_rand] = mp.random_poses(n_rand)
                    particles = new
                    W = np.full(len(particles), 1.0 / len(particles))
                    est = estimate_pose(particles, ref)
                else:
                    est = estimate_pose(particles, ref, W)  # media ponderada

            first = False

        # 5) Visualización: partículas y pose estimada
        n = len(particles)
        sel = particles if n <= MAX_SHOWN else particles[np.random.choice(n, MAX_SHOWN, replace=False)]
        WebGUI.showParticles(np.column_stack([sel, np.full(len(sel), 1)]).tolist())
        WebGUI.showPosition(est[0], est[1], est[2])

        it += 1
        if it % 10 == 0:
            t = HAL.getPose3d()
            msg = ("it %4d | N=%4d | est=(%.2f, %.2f, %.1f deg) | err=%.2f m"
                   % (it, n, est[0], est[1], math.degrees(est[2]),
                      math.hypot(est[0] - t.x, est[1] - t.y)))
            if DIAGNOSTIC and z is not None:
                zt = mp.raycast(np.array([[t.x, t.y, t.yaw]]), rel_angles, MAX_RANGE)[0]
                msg += " | |z_teor-z_real|=%.2f m" % np.mean(np.abs(zt - z))
            print(msg)

        freq.tick(RATE_HZ)
    except Exception:
        traceback.print_exc()
        time.sleep(0.5)
