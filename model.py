import numpy as np
import sympy as sp
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

t = sp.symbols('t')

# Posição inercial (norte, leste, altitude)
pn = sp.Function('pn')(t)
pe = sp.Function('pe')(t)
h = sp.Function('h')(t)

# Velocidades no corpo
u = sp.Function('u')(t)
v = sp.Function('v')(t)
w = sp.Function('w')(t)

# Atitude: arfagem (theta), rolagem (phi), guinada (psi)
theta = sp.Function('theta')(t)
phi = sp.Function('phi')(t)
psi = sp.Function('psi')(t)

# Velocidades angulares no corpo (p, q, r)
p = sp.Function('p')(t)
q = sp.Function('q')(t)
r = sp.Function('r')(t)

# Parâmetros físicos
l, m, g = sp.symbols('l m g', positive=True)
Jx, Jy, Jz = sp.symbols('Jx Jy Jz', positive=True)
sigma_phi, sigma_theta, sigma_psi = sp.symbols('sigma_phi sigma_theta sigma_psi')

# Forças e torques dos rotores
F1, F2, F3, F4 = sp.symbols('F1 F2 F3 F4')
tau1, tau2, tau3, tau4 = sp.symbols('tau1 tau2 tau3 tau4')

F = F1 + F2 + F3 + F4
tau_phi = l * (F4 - F2)
tau_theta = l * (F1 - F3)
tau_psi = tau1 + tau3 - tau2 - tau4

# Atalhos trigonométricos
cphi, sphi = sp.cos(phi), sp.sin(phi)
cth, sth, tth = sp.cos(theta), sp.sin(theta), sp.tan(theta)
cpsi, spsi = sp.cos(psi), sp.sin(psi)

# 1. Cinemática de posição (transcrição literal da imagem)
eq_pn = sp.Eq(
    sp.diff(pn, t),
    u * (cth * cpsi)
    + v * (sphi * sth * cpsi - cphi * spsi)
    - w * (sphi * spsi + cphi * cpsi * sphi)
)

eq_pe = sp.Eq(
    sp.diff(pe, t),
    u * (cth * spsi)
    + v * (sphi * sth * spsi + cphi * cth)
    - w * (cphi * spsi * sth - cpsi * sphi)
)

eq_h = sp.Eq(
    sp.diff(h, t),
    -u * sth + v * cth * sphi - w * cphi * cth
)

# 2. Dinâmica de translação (velocidades no corpo)
eq_u = sp.Eq(sp.diff(u, t), r * v - q * w - g * sth)
eq_v = sp.Eq(sp.diff(v, t), p * w - r * u + g * cth * sphi)
eq_w = sp.Eq(sp.diff(w, t), q * u - p * v - F / m + g * cphi * cth)

# 3. Cinemática de atitude (ângulos de Euler)
eq_phi = sp.Eq(sp.diff(phi, t), p + r * cphi * tth + q * sphi * tth)
eq_theta = sp.Eq(sp.diff(theta, t), q * cphi - r * sphi)
eq_psi = sp.Eq(sp.diff(psi, t), r * cphi / cth + q * sphi / cth)

# 4. Dinâmica rotacional (acoplando tau_phi, tau_theta, tau_psi via sigma_i)
eq_p = sp.Eq(sp.diff(p, t), sigma_phi * tau_phi + q * r * (Jy - Jz) / Jx)
eq_q = sp.Eq(sp.diff(q, t), sigma_theta * tau_theta + p * r * (Jx - Jz) / Jy)
eq_r = sp.Eq(sp.diff(r, t), sigma_psi * tau_psi + p * r * (Jx - Jy) / Jz)

sistema_edo = [
    eq_pn, eq_pe, eq_h,
    eq_u, eq_v, eq_w,
    eq_phi, eq_theta, eq_psi,
    eq_p, eq_q, eq_r
]

# Vetor de estados e derivadas (útil para linearização / Jacobiana)
estados = sp.Matrix([pn, pe, h, u, v, w, phi, theta, psi, p, q, r])
f_rhs = sp.Matrix([eq.rhs for eq in sistema_edo])

for eq in sistema_edo:
    sp.pprint(eq)

# --- VALIDAÇÃO ---
def Rx(a): return sp.Matrix([[1,0,0],[0,sp.cos(a),-sp.sin(a)],[0,sp.sin(a),sp.cos(a)]])
def Ry(a): return sp.Matrix([[sp.cos(a),0,sp.sin(a)],[0,1,0],[-sp.sin(a),0,sp.cos(a)]])
def Rz(a): return sp.Matrix([[sp.cos(a),-sp.sin(a),0],[sp.sin(a),sp.cos(a),0],[0,0,1]])

R = Rz(psi) * Ry(theta) * Rx(phi)          # corpo -> inercial (NED)
V, W = sp.Matrix([u,v,w]), sp.Matrix([p,q,r])
J = sp.diag(Jx, Jy, Jz)
f = f_rhs.subs({sigma_phi: 1/Jx, sigma_theta: 1/Jy, sigma_psi: 1/Jz})
pos, vd, ang, wd = f[0:3,0], f[3:6,0], f[6:9,0], f[9:12,0]
S = sp.Matrix([[0,-r,q],[r,0,-p],[-q,p,0]])
Rdot = sum((R.diff(a)*d for a, d in zip((phi,theta,psi), ang)), sp.zeros(3))

testes = {
    "posicao":    pos - sp.diag(1,1,-1)*R*V,
    "atitude":    Rdot - R*S,
    "translacao": R*(vd + W.cross(V)) - sp.Matrix([0,0,g]) - R*sp.Matrix([0,0,-F/m]),
    "rotacao":    J*wd + W.cross(J*W) - sp.Matrix([tau_phi, tau_theta, tau_psi]),
}
for nome, res in testes.items():
    erros = [i for i, e in enumerate(res) if sp.simplify(sp.expand(e)) != 0]
    print(nome, "OK" if not erros else f"ERRO nos componentes {erros}")