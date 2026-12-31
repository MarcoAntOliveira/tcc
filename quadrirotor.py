import sympy as sp
import numpy as np
# Modelo de quadrirrotor (NED, ângulos de Euler ZYX, altitude h positiva para cima)
# Base: Silva e Cunha, RMCT v.35 n.1, 2018, eqs. (1) e (2), com correções

t = sp.symbols('t')

# Posição inercial (norte, leste, altitude)
pn, pe, h = [sp.Function(n)(t) for n in ('pn', 'pe', 'h')]
# Velocidades no corpo
u, v, w = [sp.Function(n)(t) for n in ('u', 'v', 'w')]
# Atitude: rolagem, arfagem, guinada
phi, theta, psi = [sp.Function(n)(t) for n in ('phi', 'theta', 'psi')]
# Velocidades angulares no corpo
p, q, r = [sp.Function(n)(t) for n in ('p', 'q', 'r')]

# Parâmetros físicos
l, m, g = sp.symbols('l m g', positive=True)
Jx, Jy, Jz = sp.symbols('Jx Jy Jz', positive=True)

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

# 1. Cinemática de posição
eq_pn = sp.Eq(sp.diff(pn, t),
    u*cth*cpsi + v*(sphi*sth*cpsi - cphi*spsi) + w*(cphi*sth*cpsi + sphi*spsi))
eq_pe = sp.Eq(sp.diff(pe, t),
    u*cth*spsi + v*(sphi*sth*spsi + cphi*cpsi) + w*(cphi*sth*spsi - sphi*cpsi))
eq_h = sp.Eq(sp.diff(h, t),
    u*sth - v*sphi*cth - w*cphi*cth)

# 2. Dinâmica de translação (velocidades no corpo)
eq_u = sp.Eq(sp.diff(u, t), r*v - q*w - g*sth)
eq_v = sp.Eq(sp.diff(v, t), p*w - r*u + g*cth*sphi)
eq_w = sp.Eq(sp.diff(w, t), q*u - p*v - F/m + g*cphi*cth)

# 3. Cinemática de atitude
eq_phi = sp.Eq(sp.diff(phi, t), p + r*cphi*tth + q*sphi*tth)
eq_theta = sp.Eq(sp.diff(theta, t), q*cphi - r*sphi)
eq_psi = sp.Eq(sp.diff(psi, t), r*cphi/cth + q*sphi/cth)

# 4. Dinâmica rotacional (torques em N.m)
eq_p = sp.Eq(sp.diff(p, t), tau_phi/Jx + q*r*(Jy - Jz)/Jx)
eq_q = sp.Eq(sp.diff(q, t), tau_theta/Jy + p*r*(Jz - Jx)/Jy)
eq_r = sp.Eq(sp.diff(r, t), tau_psi/Jz + p*q*(Jx - Jy)/Jz)

sistema_edo = [eq_pn, eq_pe, eq_h, eq_u, eq_v, eq_w,
               eq_phi, eq_theta, eq_psi, eq_p, eq_q, eq_r]

# Vetor de estados e derivadas (útil para linearização / Jacobiana)
estados = sp.Matrix([pn, pe, h, u, v, w, phi, theta, psi, p, q, r])
f_rhs = sp.Matrix([eq.rhs for eq in sistema_edo])



# --- VALIDAÇÃO: equações x corpo rígido ---
def Rx(a): return sp.Matrix([[1,0,0],[0,sp.cos(a),-sp.sin(a)],[0,sp.sin(a),sp.cos(a)]])
def Ry(a): return sp.Matrix([[sp.cos(a),0,sp.sin(a)],[0,1,0],[-sp.sin(a),0,sp.cos(a)]])
def Rz(a): return sp.Matrix([[sp.cos(a),-sp.sin(a),0],[sp.sin(a),sp.cos(a),0],[0,0,1]])

R = Rz(psi) * Ry(theta) * Rx(phi)          # corpo -> inercial (NED)
V, W = sp.Matrix([u,v,w]), sp.Matrix([p,q,r])
J = sp.diag(Jx, Jy, Jz)
f = f_rhs
pos, vd, ang, wd = f[0:3,0], f[3:6,0], f[6:9,0], f[9:12,0]
S = sp.Matrix([[0,-r,q],[r,0,-p],[-q,p,0]])
Rdot = sum((R.diff(a)*d for a, d in zip((phi,theta,psi), ang)), sp.zeros(3))
 
 
def funcao_numerica(parametros):
    """Devolve f(x, U) -> dx/dt em NumPy.
 
    x: [pn, pe, h, u, v, w, phi, theta, psi, p, q, r]
    U: [F1, F2, F3, F4, tau1, tau2, tau3, tau4]  (N e N.m)
    parametros: dict com 'm', 'g', 'l', 'Jx', 'Jy', 'Jz'
    """
    x = sp.symbols('x0:12')
    U = [F1, F2, F3, F4, tau1, tau2, tau3, tau4]
    f = f_rhs.subs(dict(zip(estados, x)), simultaneous=True)
    f = f.subs({s: parametros[s.name] for s in (m, g, l, Jx, Jy, Jz)})
    fn = sp.lambdify([x, U], list(f), 'numpy')
    return lambda xv, Uv: np.array(fn(xv, Uv), dtype=float)
 
testes = {
    "posicao":    pos - sp.diag(1,1,-1)*R*V,
    "atitude":    Rdot - R*S,
    "translacao": R*(vd + W.cross(V)) - sp.Matrix([0,0,g]) - R*sp.Matrix([0,0,-F/m]),
    "rotacao":    J*wd + W.cross(J*W) - sp.Matrix([tau_phi, tau_theta, tau_psi]),
}
for nome, res in testes.items():
    erros = [i for i, e in enumerate(res) if sp.simplify(sp.expand(e)) != 0]
    print(nome, "OK" if not erros else f"ERRO nos componentes {erros}")

if __name__ == '__main__':
    for eq in sistema_edo:
        sp.pprint(eq)