#!/usr/bin/env python3
"""
STL мерење и склопување (offline алатка).

Од оригиналните STL делови ги мери оските на зглобовите (кругови на лежиштата /
серво-отворите), ги поставува деловите во почетна поза со контакт по оската на
зглобот и ја запишува физичката кинематска верига во robot-config.json.

Употреба:  python tools/measure_stl.py <папка_со_STL> <излезен_json>
Потребно: numpy
"""
import sys, os, json, struct
import numpy as np

# ---------------------------------------------------------------- STL I/O
def load_stl(path):
    b = open(path, 'rb').read()
    if b[:5] == b'solid' and b'facet' in b[:300]:
        v = [[float(x) for x in l.split()[1:4]] for l in b.decode(errors='ignore').splitlines()
             if l.strip().startswith('vertex')]
        return np.array(v).reshape(-1, 3, 3)
    n = struct.unpack('<I', b[80:84])[0]
    dt = np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
    return np.frombuffer(b, dtype=dt, count=n, offset=84)['v'].astype(float)

# ---------------------------------------------------------------- геометрија
def T(R=np.eye(3), p=(0, 0, 0)):
    M = np.eye(4); M[:3, :3] = R; M[:3, 3] = p; return M
def apply(M, v): return v @ M[:3, :3].T + M[:3, 3]
def frame(origin, x, z):
    x = np.asarray(x, float) / np.linalg.norm(x); z = np.asarray(z, float) / np.linalg.norm(z)
    return T(np.c_[x, np.cross(z, x), z], origin)

def fit_circle(tris, axis_R, c0, r0, depth=None, tol=0.15):
    """Кружница со приближен центар c0 и радиус r0 во рамнина нормална на третата оска
    од axis_R (3x3 ротација: редици = e1, e2, оска). Враќа (центар_2D, радиус)."""
    v = np.unique(tris.reshape(-1, 3).round(4), axis=0) @ axis_R.T
    if depth is not None: v = v[(v[:, 2] >= depth[0]) & (v[:, 2] <= depth[1])]
    q = v[np.abs(np.hypot(v[:, 0] - c0[0], v[:, 1] - c0[1]) - r0) < tol][:, :2]
    A = np.c_[2 * q, np.ones(len(q))]; b = (q ** 2).sum(1)
    s = np.linalg.lstsq(A, b, rcond=None)[0]
    return s[:2], float(np.sqrt(s[2] + s[0] ** 2 + s[1] ** 2)), len(q)

def heightmap(tris, origin, d, e1, e2, R, res, mode):
    rel = tris - origin; U = rel @ e1; V = rel @ e2; H = rel @ d
    n = int(2 * R / res) + 1; g = np.linspace(-R, R, n)
    grid = np.full((n, n), -np.inf if mode == 'max' else np.inf)
    for u, v, h in zip(U, V, H):
        if u.max() < -R or u.min() > R or v.max() < -R or v.min() > R: continue
        i0 = max(0, int((u.min() + R) / res)); i1 = min(n - 1, int(np.ceil((u.max() + R) / res)))
        j0 = max(0, int((v.min() + R) / res)); j1 = min(n - 1, int(np.ceil((v.max() + R) / res)))
        uu, vv = np.meshgrid(g[i0:i1 + 1], g[j0:j1 + 1], indexing='ij')
        den = (v[1] - v[2]) * (u[0] - u[2]) + (u[2] - u[1]) * (v[0] - v[2])
        if abs(den) < 1e-12: continue
        a = ((v[1] - v[2]) * (uu - u[2]) + (u[2] - u[1]) * (vv - v[2])) / den
        bb = ((v[2] - v[0]) * (uu - u[2]) + (u[0] - u[2]) * (vv - v[2])) / den
        c = 1 - a - bb; m = (a >= -1e-9) & (bb >= -1e-9) & (c >= -1e-9)
        if not m.any(): continue
        hh = a * h[0] + bb * h[1] + c * h[2]; sub = grid[i0:i1 + 1, j0:j1 + 1]
        sub[m] = np.maximum(sub[m], hh[m]) if mode == 'max' else np.minimum(sub[m], hh[m])
    rr = np.hypot(*np.meshgrid(g, g, indexing='ij'))
    grid[rr > R] = -np.inf if mode == 'max' else np.inf
    return grid

def contact(A, B, origin, d, R, res=0.25):
    """Колку треба делот B да се помести по +d за да го допре A (во круг R околу оската)."""
    d = np.asarray(d, float) / np.linalg.norm(d)
    t = np.array([1, 0, 0.]) if abs(d[0]) < 0.9 else np.array([0, 1, 0.])
    e1 = np.cross(d, t); e1 /= np.linalg.norm(e1); e2 = np.cross(d, e1)
    ha = heightmap(A, origin, d, e1, e2, R, res, 'max'); hb = heightmap(B, origin, d, e1, e2, R, res, 'min')
    m = np.isfinite(ha) & np.isfinite(hb)
    return float((ha[m] - hb[m]).max())

AX = {'x': np.eye(3)[[1, 2, 0]], 'y': np.eye(3)[[2, 0, 1]], 'z': np.eye(3)}   # (e1,e2,оска)

def main(stl_dir, out_json):
    P = {n: load_stl(os.path.join(stl_dir, n + '.stl')) for n in
         ['base_link', 'base_link_upper', 'arm_link_1', 'arm_link_2', 'arm_link_3', 'gripper_base',
          'gripper_part_right']}
    place = lambda M, n: apply(M, P[n].reshape(-1, 3)).reshape(-1, 3, 3)
    log = {}
    s2 = np.sqrt(2)

    # 1) Основа: оска на серво-излезот (Y во base_link), кружница r=11 околу (0, 18.176)
    (cz, cx), r, _ = fit_circle(P['base_link'], AX['y'], (18.176, 0), 11.0)
    o_bl = np.array([cx, P['base_link'][..., 1].min(), cz])          # точка на подот, на оската
    R_wb = np.array([[-1, 0, 0], [0, 0, 1], [0, 1, 0.]])            # X0=-X_bl (напред), Z0=+Y_bl (горе)
    M = {'base_link': T(R_wb, -R_wb @ o_bl)}
    W = {'base_link': place(M['base_link'], 'base_link')}
    log['base_axis_bl'] = [round(cx,4), round(cz,4), round(r,4)]

    # 2) Ротирачки диск (base_link_upper): оска n=(1,0,1)/√2, кружница r=21 на дискот
    n = np.array([1, 0, 1.]) / s2
    Rn = np.array([[0, 1, 0], [1 / s2, 0, -1 / s2], n])                    # e1, e2, оска
    (u, v), r, _ = fit_circle(P['base_link_upper'], Rn, (20, -36.0), 21.0)
    p_axis = u * Rn[0] + v * Rn[1]
    h = (P['base_link_upper'].reshape(-1, 3) - p_axis) @ n
    oU = p_axis + h.max() * n                                        # најниската точка (горе = -n)
    # рамо во base_link_upper: Y оска, r=15 околу (0, 18.176)
    (sz, sx), rs, _ = fit_circle(P['base_link_upper'], AX['y'], (18.176, 0), 15.0, depth=(6, 25))
    sh_U = np.array([sx, 0, sz])
    w = sh_U - oU; xdir = w - (w @ -n) * -n; xdir[1] = 0; xdir /= np.linalg.norm(xdir)
    oU = oU + (sh_U - oU)[1] * np.array([0, 1, 0])                    # ист Y како рамото -> y=0
    oU[1] = p_axis[1]
    F_U = frame(oU, xdir, -n)
    M0 = np.linalg.inv(F_U)
    hU = contact(W['base_link'], place(M0, 'base_link_upper'), np.zeros(3), [0, 0, 1], 49)
    M['base_link_upper'] = T(p=[0, 0, hU]) @ M0
    W['base_link_upper'] = place(M['base_link_upper'], 'base_link_upper')
    sh_W = apply(M['base_link_upper'], np.array([[sx, p_axis[1], sz]]))[0]
    log['yaw_axis_U'] = p_axis.round(3).tolist()
    log['U_contact_height'] = hU

    # 3) Надлактица (arm_link_1): серво-хорна горе (0, 131.3), серво-лежиште долу (0, 18.176)
    (hz, hx), _, _ = fit_circle(P['arm_link_1'], AX['y'], (131.3, 0), 11.05, depth=(16, 21))
    (ez, ex), _, _ = fit_circle(P['arm_link_1'], AX['y'], (18.176, 0), 15.0, depth=(6, 25))
    R1 = np.diag([-1, 1, -1.])                                       # превртена (хорната кон -Y0)
    M0 = T(R1, sh_W - R1 @ np.array([hx, 0, hz]))
    t1 = contact(W['base_link_upper'], place(M0, 'arm_link_1'), sh_W, [0, -1, 0], 22)
    M['arm_link_1'] = T(p=[0, -t1, 0]) @ M0
    W['arm_link_1'] = place(M['arm_link_1'], 'arm_link_1')
    el_W = apply(M['arm_link_1'], np.array([[ex, 0, ez]]))[0]; el_W[1] = sh_W[1]
    log['upper_arm_length'] = float(np.hypot(hx - ex, hz - ez))

    # 4) Подлактица (arm_link_2): хорна горе (0, 89.55); ролна оска долу Z, кружница r=6.5 околу (0, 4.75)
    (h2z, h2x), _, _ = fit_circle(P['arm_link_2'], AX['y'], (89.55, 0), 11.05, depth=(16, 21))
    (rx, ry), _, _ = fit_circle(P['arm_link_2'], AX['z'], (0, 4.75), 10.9, depth=(-12, -7))
    R2 = np.array([[0, 0, -1], [0, -1, 0], [-1, 0, 0.]])
    M0 = T(R2, el_W - R2 @ np.array([h2x, 0, h2z]))
    t2 = contact(W['arm_link_1'], place(M0, 'arm_link_2'), el_W, [0, 1, 0], 22)
    M['arm_link_2'] = T(p=[0, t2, 0]) @ M0
    W['arm_link_2'] = place(M['arm_link_2'], 'arm_link_2')
    roll_W = apply(M['arm_link_2'], np.array([[rx, ry, 0]]))[0]

    # 5) Зглоб (arm_link_3): ролна хорна = диск со оска Y околу (x=0, z=7.75); пич-лежиште Z околу (0,-4.75)
    (r3z, r3x), _, _ = fit_circle(P['arm_link_3'], AX['y'], (7.75, 0), 11.95, depth=(10, 24))
    (p3x, p3y), _, _ = fit_circle(P['arm_link_3'], AX['z'], (0, -4.75), 10.9, depth=(-12, -7))
    R3 = np.array([[0, -1, 0], [0, 0, 1], [-1, 0, 0.]])
    M0 = T(R3, roll_W - R3 @ np.array([r3x, 0, r3z]))
    t3 = contact(W['arm_link_2'], place(M0, 'arm_link_3'), roll_W, [1, 0, 0], 22.4)
    M['arm_link_3'] = T(p=[t3, 0, 0]) @ M0
    W['arm_link_3'] = place(M['arm_link_3'], 'arm_link_3')
    wc_W = apply(M['arm_link_3'], np.array([[p3x, p3y, r3z]]))[0]     # пресек ролна/пич = центар на зглоб

    # 6) Основа на хватачот: пич хорна оска X околу (y=25.9, z=-6.5)
    (gy, gz), _, _ = fit_circle(P['gripper_base'], AX['x'], (25.9, -6.5), 11.8, depth=(-19, -14))
    RG = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1.]])
    M0 = T(RG, wc_W - RG @ np.array([0, gy, gz]))
    tg = contact(W['arm_link_3'], place(M0, 'gripper_base'), wc_W, [0, -1, 0], 12.5)
    M['gripper_base'] = T(p=[0, -tg, 0]) @ M0

    # 7) Механизам на хватачот (во координати на gripper_base)
    zv = AX['z']
    g = {}
    g['gearPivotR'] = fit_circle(P['gripper_base'], zv, (12.058, 0.82), 6.0, depth=(0, 3))[0].tolist()
    g['gearPivotL'] = fit_circle(P['gripper_base'], zv, (-15.701, 0.82), 1.65, depth=(0, 3))[0].tolist()
    g['linkPivotR'] = fit_circle(P['gripper_base'], zv, (3.049, -20.07), 1.65, depth=(0, 3))[0].tolist()
    g['linkPivotL'] = fit_circle(P['gripper_base'], zv, (-7.451, -20.07), 1.65, depth=(0, 3))[0].tolist()
    gear = load_stl(os.path.join(stl_dir, 'gripper_gear_right.stl'))
    g['gearCenter'] = fit_circle(gear, zv, (-13.452, 2.84), 6.5, depth=(4, 6.5))[0].tolist()
    g['gearArmHole'] = fit_circle(gear, zv, (17.486, -0.418), 4.0)[0].tolist()
    g['fingerPinA'] = fit_circle(P['gripper_part_right'], zv, (-0.613, -13.375), 5.0)[0].tolist()
    g['fingerPinB'] = fit_circle(P['gripper_part_right'], zv, (21.979, -11.596), 3.606, tol=0.3)[0].tolist()
    link = load_stl(os.path.join(stl_dir, 'gripper_link.stl'))
    g['linkHole1'] = fit_circle(link, zv, (-15.14, 0), 4.4)[0].tolist()
    g['linkHole2'] = fit_circle(link, zv, (15.859, 0), 4.4)[0].tolist()
    g['plateTop'] = float(P['gripper_base'][..., 2].max())
    # затворена положба: внатрешниот раб на вилицата стига до средината (x_c + 0.5 mm)
    PgR, PlR = np.array(g['gearPivotR']), np.array(g['linkPivotR'])
    A, B = np.array(g['fingerPinA']), np.array(g['fingerPinB'])
    Lg = np.linalg.norm(np.subtract(g['gearArmHole'], g['gearCenter']))
    rho = np.arctan2(*(PlR - PgR)[::-1]) - np.arctan2(*(B - A)[::-1])
    xc = (g['gearPivotR'][0] + g['gearPivotL'][0]) / 2
    fin = P['gripper_part_right'].reshape(-1, 3); jaw = fin[:, 0] > 28
    Rr = np.array([[np.cos(rho), -np.sin(rho)], [np.sin(rho), np.cos(rho)]])
    def jaw_xy(phi):
        Fg = PgR + Lg * np.array([np.cos(phi), np.sin(phi)])
        return (fin[jaw, :2] - A) @ Rr.T + Fg
    lo, hi = np.radians(-80), np.radians(0)
    for _ in range(60):                                   # бисекција
        mid = (lo + hi) / 2
        if jaw_xy(mid)[:, 0].min() < xc + 0.5: lo = mid
        else: hi = mid
    g['armAngleClosed'] = float(np.degrees(hi)); g['armAngleOpen'] = -5.0
    jc = jaw_xy(hi)
    z_f = g['plateTop'] + 4 + 2.5                         # запчаник 4 mm + чаура 2.5 mm
    tcp_G = np.array([xc, jc[:, 1].mean(), z_f + 6.5])
    g['fingerZ'] = z_f; g['centerX'] = xc
    g['maxOpening_mm'] = float(2 * (jaw_xy(np.radians(g['armAngleOpen']))[:, 0].min() - xc))
    tcp_W = apply(M['gripper_base'], tcp_G[None])[0]

    # ---- физичка верига во почетна поза (сите оски се паралелни со оските на светот)
    joints = [
        dict(id='q1', axis=[0, 0, 1], point=[0, 0, 0]),
        dict(id='q2', axis=[0, 1, 0], point=sh_W.tolist()),
        dict(id='q3', axis=[0, 1, 0], point=el_W.tolist()),
        dict(id='q4', axis=[1, 0, 0], point=[el_W[0], roll_W[1], roll_W[2]]),
        dict(id='q5', axis=[0, 1, 0], point=wc_W.tolist()),
    ]
    link_of = {'base_link': -1, 'base_link_upper': 0, 'arm_link_1': 1, 'arm_link_2': 2,
               'arm_link_3': 3, 'gripper_base': 4}
    meshes = []
    for name, j in link_of.items():
        origin = np.zeros(3) if j < 0 else np.array(joints[j]['point'])
        Mrel = T(p=-origin) @ M[name]                     # део -> рамка на линкот (почетна поза)
        meshes.append(dict(file=name + '.stl', link=j, matrix=Mrel.T.reshape(-1).round(6).tolist()))
    out = dict(
        joints=[{**jt, 'point': np.round(jt['point'], 4).tolist()} for jt in joints],
        meshes=meshes,
        tcpHome=tcp_W.round(4).tolist(),
        gripper={k: (np.round(v, 4).tolist() if isinstance(v, list) else round(v, 4)) for k, v in g.items()},
        gripperBaseMatrix=(T(p=-np.array(joints[4]['point'])) @ M['gripper_base']).T.reshape(-1).round(6).tolist(),
        log=log,
    )
    json.dump(out, open(out_json, 'w'), indent=1, ensure_ascii=False)
    print('shoulder', sh_W.round(3), 'elbow', el_W.round(3), 'roll pt', roll_W.round(3), 'wrist', wc_W.round(3))
    print('TCP home', tcp_W.round(3), ' contacts', hU, t1, t2, t3, tg)
    print('gripper closed angle', g['armAngleClosed'], 'max opening', g['maxOpening_mm'])

if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
