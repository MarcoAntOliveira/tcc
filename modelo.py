import numpy as np
import sympy as sp
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

t = sp.symbols('t')
theta = sp.Function('theta')(t)
phi = sp
i, j, k = sp.symbols('i j k', commutative=False)   # <- unica mudanca na declaracao

# rules (agora como regras de substituicao em vez de atribuicoes)
rules = [
    (i*i, -1),
    (j*j, -1),
    (k*k, -1),

    (i*j, k),
    (j*k, i),
    (k*i, j),

    # consequencias (anti-comutatividade)
    (j*i, -k),
    (k*j, -i),
    (i*k, -j),
    (i*j*k, -1),
]

def reduz(expr):
    """aplica as regras ate nao mudar mais"""
    expr = sp.expand(expr)
    while True:
        novo = sp.expand(expr.subs(rules))
        if novo == expr:
            return expr
        expr = novo

# verificacao das propriedades
print("i*i   =", reduz(i*i))
print("j*j   =", reduz(j*j))
print("k*k   =", reduz(k*k))
print("i*j*k =", reduz(i*j*k))
print("i*j   =", reduz(i*j))
print("j*k   =", reduz(j*k))
print("k*i   =", reduz(k*i))
print("j*i   =", reduz(j*i), " (nao comuta)")

# grafico: q(t) = cos t + i sin t  ->  q^n = cos(nt) + i sin(nt)
q = sp.cos(t) + i*sp.sin(t)
q_ =sp.conjugate(q)
v  = 1*i + 2*j + 0*k             # (1, 2, 0) como quatérnio puro

v_ = reduz(q*v*q_)               # reduz() é a função das regras que já tínhamos
comps = [sp.simplify(sp.expand_trig(v_.coeff(x, 1))) for x in (i, j, k)]
print(comps)
# cinematica: q_dot = 1/2 * q ⊗ (0, w)   (w no corpo)
def qmul(a, b):
    w1,x1,y1,z1 = a; w2,x2,y2,z2 = b
    return np.array([w1*w2 - x1*x2 - y1*y2 - z1*z2,
                     w1*x2 + x1*w2 + y1*z2 - z1*y2,
                     w1*y2 - x1*z2 + y1*w2 + z1*x2,
                     w1*z2 + x1*y2 - y1*x2 + z1*w2])
 
def rhs(t, y):
    wv, q = y[:3], y[3:]
    q_dot = 0.5 * qmul(q, np.r_[0, wv])
    return np.r_[f(*wv), q_dot]
 

# qe  = qmul(conj(qd), q)
# qe  = qe if qe[0] >= 0 else -qe
# tau = -kp * 2*qe[2] - kd*w
# w_dot = tau / Jy
# q_dot = 0.5 * qmul(q, [0, 0, w, 0])

# v_ = q*v*q_

# tt = np.linspace(0, 2*np.pi, 300)
# for n in (1, 2, 3):
#     qn = reduz(q**n)
#     re = sp.lambdify(t, qn.coeff(i, 0), 'numpy')
#     im = sp.lambdify(t, qn.coeff(i, 1), 'numpy')
#     print(f"q^{n} =", qn)
#     plt.plot(tt, re(tt) * np.ones_like(tt), label=f"Re q^{n}")
#     plt.plot(tt, im(tt) * np.ones_like(tt), '--', label=f"i q^{n}")
# plt.xlabel("t"); plt.legend(); plt.grid(True)
# plt.savefig("quat2.png", dpi=120)