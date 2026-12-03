# Asignatura: Robotica Movil                            #
# Robot que construye un mapa en un almacen industrial  #
# Creador: Cristina Homobono Fernández                  #
# Fecha: 03/12/2026                                     #

# ---------------- Imports ----------------
import math
import time
from collections import deque

import numpy as np

import HAL
import WebGUI as GUI
import cv2

# ---------------- Configuración ----------------
ODOM_SOURCE = "getOdom"         # Se puede modificar para usar getOdom2 y getOdom3

NAV_WITH_MAP_ODOM = True

LASER_ANGLE_OFFSET = math.pi / 2    # la HAL suma pi/2 a los angulos de ROS; si el mapa sale girado 90 grados, ponerlo a 0.0
MAX_USE_RANGE = 3.4             # alcance maximo del laser que se usa para el mapa
BEAM_STEP = 1                   # usar 1 de cada N rayos

# Modelo sensorial axial
P_OCC = 0.85                    # probabilidad de la celda del impacto
P_FREE = 0.30                   # probabilidad de las celdas atravesadas por el rayo antes del impacto
HIT_THICKNESS = 0.05            # semiancho de la zona "ocupada" en el impacto
RANGE_DECAY = 0.5
L0 = 0.0

# Saturacion del log-odds
L_MIN = -3.5
L_MAX = 3.5

# Umbrales para el planificador
L_OCC_TH = 1.0                  # l > 1.0 (p > 0.73) -> ocupado
L_FREE_TH = -1.0                # l < -1.0 (p < 0.27) -> libre

# Rejilla gruesa para planificar
COARSE = 3                      # pixeles del mapa por celda gruesa
ROBOT_RADIUS = 0.50             # radio para inflar obstaculos (robot + margen)
MIN_FRONTIER_SIZE = 2           # celdas de frontera vecinas para considerarla valida
MIN_GOAL_DIST = 0.6
BLACKLIST_RADIUS = 0.8          # radio alrededor de un objetivo descartado
GOAL_TIMEOUT = 60.0             # tiempo maximo por objetivo
REPLAN_PERIOD = 2.0             # cada cuanto se replanifica

# Control
V_MAX = 0.45
W_MAX = 0.6
K_W = 1.2                       # ganancia proporcional del giro
LOOKAHEAD = 0.4
GOAL_TOLERANCE = 0.35
TURN_IN_PLACE_ANGLE = 0.7
SAFE_DIST = 0.45
HALF_WIDTH = 0.33               # semiancho del pasillo de avance (robot + margen)
SIDE_DIST = 0.40                # si hay un obstaculo cercano va despacio

DT = 0.1                        # periodo del bucle
DISPLAY_PERIOD = 0.5            # periodo de refresco del mapa en el GUI
DRAW_PLAN = True 

now = time.time

# ---------------- Utilidades ----------------
MAP_H, MAP_W = 970, 1500      


def wrap_angle(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


_warned = set()


def get_pose(source):
    f = getattr(HAL, source, None)
    if f is None:
        if source not in _warned:
            print("[AVISO] HAL.%s no existe en esta versión, uso HAL.getOdom" % source)
            _warned.add(source)
        f = HAL.getOdom
    p = f()
    return p.x, p.y, p.yaw


def calibrate_transform():
    def pose_to_map(x, y):
        r = GUI.poseToMap(x, y, 0.0)
        return float(r[0]), float(r[1])
    c0, r0 = pose_to_map(0.0, 0.0)
    cx, rx = pose_to_map(10.0, 0.0)
    cy, ry = pose_to_map(0.0, 10.0)
    A = np.array([[(rx - r0) / 10.0, (ry - r0) / 10.0],
                  [(cx - c0) / 10.0, (cy - c0) / 10.0]])
    b = np.array([r0, c0])
    return A, b


A_W2P, B_W2P = calibrate_transform()
A_P2W = np.linalg.inv(A_W2P)
RES = 1.0 / math.sqrt(abs(np.linalg.det(A_W2P)))
print("Mapa %dx%d, resolución %.3f m/px" % (MAP_W, MAP_H, RES))


def world_to_px(x, y):
    r = A_W2P[0, 0] * x + A_W2P[0, 1] * y + B_W2P[0]
    c = A_W2P[1, 0] * x + A_W2P[1, 1] * y + B_W2P[1]
    return r, c


def px_to_world(r, c):
    v = A_P2W @ np.array([r - B_W2P[0], c - B_W2P[1]])
    return float(v[0]), float(v[1])


def logit(p):
    return math.log(p / (1.0 - p))


# ---------------- Mapa de ocupación (log-odds) ----------------
L = np.full((MAP_H, MAP_W), L0, dtype=np.float32)   # log-odds de cada celda

MAX_STEPS = int(MAX_USE_RANGE / (0.5 * RES)) + 2
S_SAMPLES = np.arange(MAX_STEPS, dtype=np.float32) * (0.5 * RES)    # muestreo a lo largo del rayo


def axial_prob(p0, d, rmax):
    """Probabilidad del modelo inverso a distancia d: decae hacia 0.5."""
    k = 1.0 - RANGE_DECAY * np.clip(d / rmax, 0.0, 1.0)
    return 0.5 + (p0 - 0.5) * k


def integrate_scan(laser, x, y, yaw):
    vals = np.asarray(laser.values, dtype=np.float32)
    n = len(vals)
    if n == 0:
        return
    inc = (laser.maxAngle - laser.minAngle) / (n - 1) if n > 1 else 0.0
    ang = laser.minAngle + inc * np.arange(n) - LASER_ANGLE_OFFSET + yaw    # angulo de cada rayo en el mundo
    rmin = max(float(getattr(laser, "minRange", 0.0)), 0.05)
    rmax_s = float(getattr(laser, "maxRange", MAX_USE_RANGE))
    if not np.isfinite(rmax_s) or rmax_s <= 0:
        rmax_s = MAX_USE_RANGE
    rlim = min(rmax_s, MAX_USE_RANGE)

    idx = np.arange(0, n, BEAM_STEP)
    vals, ang = vals[idx], ang[idx]
    ok = ~np.isnan(vals) & (vals >= rmin)
    vals, ang = vals[ok], ang[ok]
    hit = np.isfinite(vals) & (vals < rmax_s * 0.98) & (vals <= rlim)
    r_eff = np.where(hit, vals, rlim)

    s = S_SAMPLES[None, :]
    cos_a, sin_a = np.cos(ang)[:, None], np.sin(ang)[:, None]
    xs = x + s * cos_a
    ys = y + s * sin_a
    rr, cc = world_to_px(xs, ys)
    rr = np.rint(rr).astype(np.int32)
    cc = np.rint(cc).astype(np.int32)
    inside = (rr >= 0) & (rr < MAP_H) & (cc >= 0) & (cc < MAP_W)

    r_col = r_eff[:, None]
    free_mask = inside & (s < r_col - HIT_THICKNESS)
    occ_mask = inside & hit[:, None] & (np.abs(s - r_col) <= HIT_THICKNESS)

    rh, ch = world_to_px(x + vals[hit] * np.cos(ang[hit]),
                         y + vals[hit] * np.sin(ang[hit]))
    rh = np.rint(rh).astype(np.int32)
    ch = np.rint(ch).astype(np.int32)
    inside_hit = (rh >= 0) & (rh < MAP_H) & (ch >= 0) & (ch < MAP_W)

    lin_occ = np.concatenate([(rr * MAP_W + cc)[occ_mask], (rh * MAP_W + ch)[inside_hit]])
    d_occ = np.concatenate([np.broadcast_to(s, rr.shape)[occ_mask], vals[hit][inside_hit]])
    lin_free = (rr * MAP_W + cc)[free_mask]
    d_free = np.broadcast_to(s, rr.shape)[free_mask]

    lin_occ, i_o = np.unique(lin_occ, return_index=True)
    d_occ = d_occ[i_o]
    lin_free, i_f = np.unique(lin_free, return_index=True)
    d_free = d_free[i_f]
    keep = ~np.isin(lin_free, lin_occ, assume_unique=True)
    lin_free, d_free = lin_free[keep], d_free[keep]

    Lf = L.reshape(-1)
    p_o = axial_prob(P_OCC, d_occ, rlim)
    p_f = axial_prob(P_FREE, d_free, rlim)
    # regla de Bayes en log-odds + saturacion
    Lf[lin_occ] = np.clip(Lf[lin_occ] + np.log(p_o / (1 - p_o)) - L0, L_MIN, L_MAX)
    Lf[lin_free] = np.clip(Lf[lin_free] + np.log(p_f / (1 - p_f)) - L0, L_MIN, L_MAX)


def mark_footprint_free(x, y, radius=0.25):
    r, c = world_to_px(x, y)
    rp = int(radius / RES) + 1
    r0, r1 = max(int(r) - rp, 0), min(int(r) + rp + 1, MAP_H)
    c0, c1 = max(int(c) - rp, 0), min(int(c) + rp + 1, MAP_W)
    if r0 >= r1 or c0 >= c1:
        return
    yy, xx = np.mgrid[r0:r1, c0:c1]
    m = (yy - r) ** 2 + (xx - c) ** 2 <= rp * rp
    sub = L[r0:r1, c0:c1]
    sub[m] = np.clip(sub[m] + logit(P_FREE), L_MIN, L_MAX)


def map_image():
    p = 1.0 / (1.0 + np.exp(-L))
    return (255.0 * (1.0 - p)).astype(np.uint8)


# ---------------- Rejilla gruesa, fronteras y planificación ----------------
HC, WC = MAP_H // COARSE, MAP_W // COARSE
INFLATE_CELLS = int(math.ceil(ROBOT_RADIUS / (RES * COARSE)))
NEIGH8 = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]


def dilate(mask, radius):
    if radius <= 0:
        return mask.copy()
    if cv2 is not None:
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * radius + 1, 2 * radius + 1))
        return cv2.dilate(mask.astype(np.uint8), k) > 0
    out = mask.copy()
    H, W = mask.shape
    for dr in range(-radius, radius + 1):
        for dc in range(-radius, radius + 1):
            if dr * dr + dc * dc > radius * radius:
                continue
            src = mask[max(0, -dr):H - max(0, dr), max(0, -dc):W - max(0, dc)]
            out[max(0, dr):H - max(0, -dr), max(0, dc):W - max(0, -dc)] |= src
    return out


def coarse_grid():
    lb = L[:HC * COARSE, :WC * COARSE].reshape(HC, COARSE, WC, COARSE)
    occ = (lb > L_OCC_TH).any(axis=(1, 3))
    n_free = (lb < L_FREE_TH).sum(axis=(1, 3))
    free = (n_free >= (COARSE * COARSE) // 3) & ~occ
    unknown = ~occ & ~free
    clearance = np.full(occ.shape, INFLATE_CELLS + 1, dtype=np.int32)
    for k in range(INFLATE_CELLS, -1, -1):
        clearance[dilate(occ, k)] = k
    inflated = clearance <= INFLATE_CELLS
    return occ, free, unknown, inflated, clearance


def count_neighbors(mask, r=2):
    m = mask.astype(np.int32)
    p = np.pad(m, r)
    out = np.zeros_like(m)
    H, W = m.shape
    for dr in range(2 * r + 1):
        for dc in range(2 * r + 1):
            out += p[dr:dr + H, dc:dc + W]
    return out


def in_blacklist(rc, cc, blacklist):
    if not blacklist:
        return False
    x, y = px_to_world((rc + 0.5) * COARSE, (cc + 0.5) * COARSE)
    return any(math.hypot(x - bx, y - by) < BLACKLIST_RADIUS for bx, by in blacklist)


def plan(x, y, blacklist, current_goal=None):
    occ, free, unknown, inflated, clearance = coarse_grid()
    passable = free & ~inflated
    frontier = passable & dilate(unknown, 1)
    frontier &= count_neighbors(frontier, 2) >= MIN_FRONTIER_SIZE

    r, c = world_to_px(x, y)
    start_r, start_c = int(r // COARSE), int(c // COARSE)
    if not (0 <= start_r < HC and 0 <= start_c < WC):
        return None, None
    escape_r = INFLATE_CELLS + 2
    r0, r1 = max(start_r - escape_r, 0), min(start_r + escape_r + 1, HC)
    c0, c1 = max(start_c - escape_r, 0), min(start_c + escape_r + 1, WC)
    own_clear = max(clearance[start_r, start_c], 1)
    passable[r0:r1, c0:c1] |= ~unknown[r0:r1, c0:c1] & (clearance[r0:r1, c0:c1] >= own_clear)
    passable[start_r, start_c] = True

    min_d = MIN_GOAL_DIST / (RES * COARSE)
    parent = -np.ones((HC, WC), dtype=np.int64)
    visited = np.zeros((HC, WC), dtype=bool)
    visited[start_r, start_c] = True
    queue = deque([(start_r, start_c)])
    goal_keep = None    # objetivo actual si se alcanza
    goal_new = None     # primera frontera nueva encontrada
    if current_goal is not None:
        gr, gc = current_goal
        g_r0, g_r1 = max(gr - 1, 0), min(gr + 2, HC)
        g_c0, g_c1 = max(gc - 1, 0), min(gc + 2, WC)
        if not frontier[g_r0:g_r1, g_c0:g_c1].any():     # ya no es frontera
            current_goal = None
    while queue:
        cur_r, cur_c = queue.popleft()
        if current_goal is not None and (cur_r, cur_c) == tuple(current_goal):
            goal_keep = (cur_r, cur_c)
            break
        if (goal_new is None and frontier[cur_r, cur_c]
                and math.hypot(cur_r - start_r, cur_c - start_c) >= min_d
                and not in_blacklist(cur_r, cur_c, blacklist)):
            goal_new = (cur_r, cur_c)
            if current_goal is None:
                break
        for dr, dc in NEIGH8:
            nr, nc = cur_r + dr, cur_c + dc
            if 0 <= nr < HC and 0 <= nc < WC and not visited[nr, nc] and passable[nr, nc]:
                visited[nr, nc] = True
                parent[nr, nc] = cur_r * WC + cur_c
                queue.append((nr, nc))
    goal = goal_keep if goal_keep is not None else goal_new
    if goal is None:
        return None, None
    path = []
    cur_r, cur_c = goal
    while (cur_r, cur_c) != (start_r, start_c):     # se reconstruye el camino hacia atras
        path.append(px_to_world((cur_r + 0.5) * COARSE, (cur_c + 0.5) * COARSE))
        p = parent[cur_r, cur_c]
        cur_r, cur_c = int(p // WC), int(p % WC)
    path.reverse()
    return goal, path


# ---------------- Control ----------------
def distances(laser):
    vals = np.asarray(laser.values, dtype=np.float32)
    n = len(vals)
    if n == 0:
        return float("inf"), float("inf")
    inc = (laser.maxAngle - laser.minAngle) / (n - 1) if n > 1 else 0.0
    ang = laser.minAngle + inc * np.arange(n) - LASER_ANGLE_OFFSET
    rmin = max(float(getattr(laser, "minRange", 0.0)), 0.05)
    ok = np.isfinite(vals) & (vals >= rmin)
    vals, ang = vals[ok], ang[ok]
    if len(vals) == 0:
        return float("inf"), float("inf")
    lon = vals * np.cos(ang)        # hacia delante
    lat = vals * np.sin(ang)        # hacia la izquierda
    m = (lon > 0) & (np.abs(lat) < HALF_WIDTH)
    d_front = float(lon[m].min()) if m.any() else float("inf")
    m_side = lon > -0.1
    d_side = float(vals[m_side].min()) if m_side.any() else float("inf")
    return d_front, d_side


def rear_distance(laser):
    vals = np.asarray(laser.values, dtype=np.float32)
    n = len(vals)
    if n < 2:
        return float("inf")
    inc = (laser.maxAngle - laser.minAngle) / (n - 1)
    ang = laser.minAngle + inc * np.arange(n) - LASER_ANGLE_OFFSET
    rmin = max(float(getattr(laser, "minRange", 0.0)), 0.05)
    lon = vals * np.cos(ang)
    lat = vals * np.sin(ang)
    m = np.isfinite(vals) & (vals >= rmin) & (lon < 0) & (np.abs(lat) < HALF_WIDTH)
    return float(-lon[m].max()) if m.any() else float("inf")


#def wrap_array(a):
#    return (a + np.pi) % (2 * np.pi) - np.pi


def follow_path(path, x, y, yaw, d_front, d_side):
    if not path:
        return 0.0, 0.0, True
    gx, gy = path[-1]
    if math.hypot(gx - x, gy - y) < GOAL_TOLERANCE:
        return 0.0, 0.0, True
    d = [math.hypot(px - x, py - y) for px, py in path]
    i0 = int(np.argmin(d))
    del path[:i0]
    tx, ty = path[-1]
    for px, py in path:
        if math.hypot(px - x, py - y) >= LOOKAHEAD:
            tx, ty = px, py
            break
    err = wrap_angle(math.atan2(ty - y, tx - x) - yaw)
    if abs(err) > TURN_IN_PLACE_ANGLE:      # error grande: gira sin avanzar
        return 0.0, math.copysign(W_MAX, err), False
    w = max(-W_MAX, min(W_MAX, K_W * err))
    v = V_MAX * (1.0 - abs(err) / TURN_IN_PLACE_ANGLE * 0.7)
    if d_front < SAFE_DIST:
        v = 0.0
    elif d_front < 2 * SAFE_DIST:
        v *= (d_front - SAFE_DIST) / SAFE_DIST
    if d_side < SIDE_DIST:
        v = min(v, 0.10)    # pasar despacio junto a obstaculos
    return v, w, False


# ---------------- Estado del bucle principal ----------------
blacklist = []
goal, path = None, None
t_goal = now()
t_plan = 0.0
t_display = 0.0
t_blocked = None
prog_ref = None                 # (t, x, y) para detectar atascos
no_frontier_count = 0
turn_left = 2 * math.pi         # giro inicial para ver alrededor
yaw_prev = None
reverse_until = 0.0
finished = False
failures = [0]                  # fallos con el objetivo actual


def failure(reason, back=True):
    global goal, path, reverse_until, t_plan
    failures[0] += 1
    if failures[0] >= 3 or reason == "tiempo agotado":
        gx, gy = px_to_world((goal[0] + 0.5) * COARSE,
                             (goal[1] + 0.5) * COARSE)
        blacklist.append((gx, gy))
        print("Objetivo descartado (%s)" % reason)
        goal, path = None, None
    else:
        print("Recuperación (%s)" % reason)
        t_plan = 0.0    # fuerza replanificar
    if back:
        reverse_until = t + 1.5
    HAL.setV(0.0)
    HAL.setW(0.0)


# ---------------- Bucle principal ----------------
while True:
    t = now()
    laser = HAL.getLaserData()
    xm, ym, yawm = get_pose(ODOM_SOURCE)
    if NAV_WITH_MAP_ODOM:
        xn, yn, yawn = xm, ym, yawm
    else:
        xn, yn, yawn = get_pose("getPose3d")

    # ---------------- Mapeo ----------------
    integrate_scan(laser, xm, ym, yawm)
    mark_footprint_free(xm, ym)

    if t - t_display > DISPLAY_PERIOD:
        img = map_image()
        if DRAW_PLAN and not finished:
            if path:
                for px, py in path:ç
                    r, c = world_to_px(px, py)
                    r, c = int(round(r)), int(round(c))
                    if 1 <= r < MAP_H - 1 and 1 <= c < MAP_W - 1:
                        img[r - 1:r + 2, c - 1:c + 2] = 170
            if goal is not None:
                r = int((goal[0] + 0.5) * COARSE)
                c = int((goal[1] + 0.5) * COARSE)
                img[max(r - 3, 0):r + 4, max(c - 3, 0):c + 4] = 60
        GUI.setUserMap(img)
        t_display = t

    if finished:
        HAL.setV(0.0)
        HAL.setW(0.0)
        time.sleep(max(0.0, DT - (now() - t)))
        continue

    d_front, d_side = distances(laser)

    # ---------------- Giro inicial / giro de barrido ----------------
    if turn_left > 0:
        if yaw_prev is not None:
            turn_left -= abs(wrap_angle(yawn - yaw_prev))
        yaw_prev = yawn
        HAL.setV(0.0)
        HAL.setW(W_MAX)
        time.sleep(max(0.0, DT - (now() - t)))
        continue
    yaw_prev = None

    # ---------------- Marcha atrás de escape ----------------
    if t < reverse_until:
        HAL.setV(-0.15 if rear_distance(laser) > 0.45 else 0.0)
        HAL.setW(0.0)
        time.sleep(max(0.0, DT - (now() - t)))
        continue

    # ---------------- Planificación ----------------
    if goal is None or t - t_plan > REPLAN_PERIOD:
        new_goal, new_path = plan(xn, yn, blacklist, goal)
        t_plan = t
        if new_goal is None:
            goal, path = None, None
            no_frontier_count += 1
            if no_frontier_count == 3:
                print("Sin fronteras alcanzables: barrido de 360º")
                turn_left = 2 * math.pi
            elif no_frontier_count >= 6:
                print("EXPLORACIÓN COMPLETA")
                finished = True
            HAL.setV(0.0)
            HAL.setW(0.0)
            time.sleep(max(0.0, DT - (now() - t)))
            continue
        no_frontier_count = 0
        if goal is None or tuple(new_goal) != tuple(goal):
            t_goal = t
            failures[0] = 0
            prog_ref = (t, xn, yn)
            print("Nuevo objetivo de frontera:", px_to_world(
                (new_goal[0] + 0.5) * COARSE, (new_goal[1] + 0.5) * COARSE))
        goal, path = new_goal, new_path

    # ---------------- Control ----------------
    v, w, arrived = follow_path(path, xn, yn, yawn, d_front, d_side)
    if arrived:
        goal, path = None, None
        HAL.setV(0.0)
        HAL.setW(0.0)
        time.sleep(max(0.0, DT - (now() - t)))
        continue

    # ---------------- Atascos ----------------
    if v == 0.0 and d_front < SAFE_DIST and abs(w) < W_MAX * 0.99:
        t_blocked = t_blocked or t
    else:
        t_blocked = None
    if t_blocked is not None and t - t_blocked > 2.0:
        t_blocked = None
        failure("obstáculo delante")
        continue
    if t - t_goal > GOAL_TIMEOUT:
        failure("tiempo agotado", back=False)
        continue
    if prog_ref is not None and t - prog_ref[0] > 10.0:
        if math.hypot(xn - prog_ref[1], yn - prog_ref[2]) < 0.2:
            failure("sin progreso")
        prog_ref = (t, xn, yn)
        if reverse_until > t:
            continue

    HAL.setV(v)
    HAL.setW(w)
    time.sleep(max(0.0, DT - (now() - t)))
