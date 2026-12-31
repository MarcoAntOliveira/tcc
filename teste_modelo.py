"""Testes do modelo em modelo.py. Rodar: python3 teste_modelo.py"""
import numpy as np
import sympy as sp
import quadrirotor as md

# Tabela 1 do artigo (Crazyflie)
P = dict(m=1.875e-2, g=9.81, l=4.25e-2, Jx=1.81e-5, Jy=1.82e-5, Jz=1.92e-5)
falhas = []


def checa(nome, condicao):
    print(f"[{'OK' if condicao else 'FALHOU'}] {nome}")
    if not condicao:
        falhas.append(nome)


def simula(f, x0, U, T=0.5, dt=1e-3):
    """Runge-Kutta de 4a ordem com entrada constante."""
    x = np.array(x0, dtype=float)
    for _ in range(round(T / dt)):
        k1 = f(x, U)
        k2 = f(x + dt/2*k1, U)
        k3 = f(x + dt/2*k2, U)
        k4 = f(x + dt*k3, U)
        x = x + dt/6*(k1 + 2*k2 + 2*k3 + k4)
    return x


def Rx(a): return sp.Matrix([[1, 0, 0], [0, sp.cos(a), -sp.sin(a)], [0, sp.sin(a), sp.cos(a)]])
def Ry(a): return sp.Matrix([[sp.cos(a), 0, sp.sin(a)], [0, 1, 0], [-sp.sin(a), 0, sp.cos(a)]])
def Rz(a): return sp.Matrix([[sp.cos(a), -sp.sin(a), 0], [sp.sin(a), sp.cos(a), 0], [0, 0, 1]])


def testes_simbolicos():
    print("--- Consistência simbólica ---")
    R = Rz(md.psi) * Ry(md.theta) * Rx(md.phi)
    V = sp.Matrix([md.u, md.v, md.w])
    W = sp.Matrix([md.p, md.q, md.r])
    J = sp.diag(md.Jx, md.Jy, md.Jz)
    f = md.f_rhs
    pos, vd, ang, wd = f[0:3, 0], f[3:6, 0], f[6:9, 0], f[9:12, 0]
    S = sp.Matrix([[0, -md.r, md.q], [md.r, 0, -md.p], [-md.q, md.p, 0]])
    Rdot = sum((R.diff(a)*d for a, d in zip((md.phi, md.theta, md.psi), ang)), sp.zeros(3))
    residuos = {
        "posicao": pos - sp.diag(1, 1, -1)*R*V,
        "atitude": Rdot - R*S,
        "translacao": R*(vd + W.cross(V)) - sp.Matrix([0, 0, md.g]) - R*sp.Matrix([0, 0, -md.F/md.m]),
        "rotacao": J*wd + W.cross(J*W) - sp.Matrix([md.tau_phi, md.tau_theta, md.tau_psi]),
    }
    for nome, res in residuos.items():
        checa(nome, all(sp.simplify(sp.expand(e)) == 0 for e in res))


def testes_numericos():
    print("--- Casos de teste ---")
    f = md.funcao_numerica(P)
    zero = np.zeros(12)
    peso4 = P['m']*P['g']/4
    pairado = np.array([peso4]*4 + [0]*4)
    T = 0.5

    x = simula(f, zero, pairado, T)
    checa("pairado: nada se move", np.allclose(x, 0, atol=1e-10))

    x = simula(f, zero, np.zeros(8), T)
    checa("queda livre: h = -g t^2/2, w = g t",
          np.isclose(x[2], -P['g']*T**2/2) and np.isclose(x[5], P['g']*T))

    d = 1e-4   # N
    # rolagem positiva: F4 > F2 -> vai para a direita (pe > 0)
    x = simula(f, zero, pairado + [0, -d, 0, d, 0, 0, 0, 0], T)
    acc = 2*d*P['l']/P['Jx']
    checa("torque de rolagem: phi, p e sentido lateral",
          np.isclose(x[9], acc*T) and np.isclose(x[6], acc*T**2/2) and x[1] > 0 and x[4] > 0)

    # arfagem positiva: F1 > F3 -> nariz sobe e vai para trás (pn < 0)
    x = simula(f, zero, pairado + [d, 0, -d, 0, 0, 0, 0, 0], T)
    acc = 2*d*P['l']/P['Jy']
    checa("torque de arfagem: theta, q e sentido longitudinal",
          np.isclose(x[10], acc*T) and np.isclose(x[7], acc*T**2/2) and x[0] < 0 and x[3] < 0)

    e = 1e-6   # N.m
    x = simula(f, zero, pairado + [0, 0, 0, 0, e, 0, e, 0], T)
    acc = 2*e/P['Jz']
    checa("torque de guinada: só psi e r mudam",
          np.isclose(x[11], acc*T) and np.isclose(x[8], acc*T**2/2)
          and np.allclose(x[[0, 1, 2, 3, 4, 5, 6, 7, 9, 10]], 0, atol=1e-10))


def testes_invariantes():
    print("--- Invariantes (sem empuxo e sem torque) ---")
    # inércias bem diferentes, para os termos giroscópicos aparecerem
    Pa = dict(P, Jx=1e-5, Jy=2e-5, Jz=3e-5)
    f = md.funcao_numerica(Pa)
    J = np.diag([Pa['Jx'], Pa['Jy'], Pa['Jz']])
    Rn = sp.lambdify([md.phi, md.theta, md.psi],
                     Rz(md.psi)*Ry(md.theta)*Rx(md.phi), 'numpy', dummify=True)

    def grandezas(x):
        V, ang, W = x[3:6], x[6:9], x[9:12]
        R = Rn(*ang)
        e_rot = 0.5*W @ J @ W
        e_trans = 0.5*Pa['m']*V @ V + Pa['m']*Pa['g']*x[2]
        H = R @ J @ W                                 # momento angular inercial
        v_h = (R @ V)[:2]                             # velocidade horizontal
        return e_rot, e_trans, H, v_h

    x0 = np.array([0, 0, 0,  1.0, -0.5, 0.3,  0.2, -0.1, 0.4,  2.0, 1.0, 1.5])
    a = grandezas(x0)
    b = grandezas(simula(f, x0, np.zeros(8), T=1.0))
    nomes = ["energia de rotação", "energia cinética + potencial",
             "momento angular (inercial)", "velocidade horizontal (inercial)"]
    for nome, ai, bi in zip(nomes, a, b):
        checa(nome, np.allclose(ai, bi, rtol=1e-6, atol=0))


if __name__ == '__main__':
    testes_simbolicos()
    testes_numericos()
    testes_invariantes()
    print(f"\n{len(falhas)} falha(s)")
    raise SystemExit(1 if falhas else 0)