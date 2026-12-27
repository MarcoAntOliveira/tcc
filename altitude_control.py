import numpy as np

# ---------- quaternios [w, x, y, z] ----------
def qmul(a, b):
    w1,x1,y1,z1 = a; w2,x2,y2,z2 = b
    return np.array([w1*w2 - x1*x2 - y1*y2 - z1*z2,
                     w1*x2 + x1*w2 + y1*z2 - z1*y2,
                     w1*y2 - x1*z2 + y1*w2 + z1*x2,
                     w1*z2 + x1*y2 - y1*x2 + z1*w2])
def qinv(q):   return q*np.array([1,-1,-1,-1])/np.dot(q,q)
def qcanon(q): return q if q[0] >= 0 else -q
def qnorm(q):  return q/np.linalg.norm(q)
def qaxang(v): # vetor de rotacao -> quaternio
    v = np.asarray(v, float)
    a = np.linalg.norm(v)
    return np.r_[1,0,0,0] if a < 1e-9 else np.r_[np.cos(a/2), np.sin(a/2)*v/a]
def qrot(q, v):  return qmul(qmul(q, np.r_[0, v]), qinv(q))[1:]
def qzaxis(q):   # q.dcm_z(): eixo z do corpo no mundo
    w,x,y,z = q
    return np.array([2*(x*z + w*y), 2*(y*z - w*x), 1 - 2*(x*x + y*y)])
def qfromvecs(a, b):  # rotacao minima de a para b (Quatf(e_z, e_z_d))
    q = np.r_[1 + np.dot(a, b), np.cross(a, b)]
    return qnorm(q)

# ---------- controlador (AttitudeControl::update) ----------
class AttCtrl:
    def __init__(self, kp=(6.5, 6.5, 2.8), yaw_w=0.4, wn=20.0, ff=0.0,
                 ff_max=0.0, rate_lim=(3.5, 3.5, 3.5)):
        self.kp = np.array(kp, float)
        self.yaw_w = np.clip(yaw_w, 0, 1)
        if self.yaw_w > 1e-4: self.kp[2] /= self.yaw_w   # compensa o peso
        self.wn, self.kq = max(wn, 0.1), max(wn, 0.1)**2
        self.ff, self.ff_max = ff, ff_max
        self.rate_lim = np.array(rate_lim, float)
        self.q_ref = None
        self.w_corr = np.zeros(3); self.w_cmd = np.zeros(3)

    def set_setpoint(self, qd, yawspeed=np.nan, dt=-1.0):
        qd = qnorm(np.asarray(qd, float))
        if self.q_ref is not None and dt > 0:
            self._propagate(qd, yawspeed, dt)
        else:                                  # primeira chamada: "snap"
            self.q_ref, self.w_corr, self.w_cmd = qd, np.zeros(3), np.zeros(3)

    def _propagate(self, qd, yawspeed, dt):
        # modelo de referencia 2a ordem criticamente amortecido (discretizacao exata)
        qri = qinv(self.q_ref)
        yaw_axis = qzaxis(qri)
        w_cmd = yaw_axis*yawspeed if np.isfinite(yawspeed) else np.zeros(3)
        e = 2*qcanon(qmul(qri, qd))[1:]
        wdt = self.wn*dt; emt = np.exp(-wdt)
        a, b = (1+wdt)*emt, dt*emt
        gam, dlt = self.kq*dt*emt, (1-wdt)*emt
        dphi = (1-a)*e + b*self.w_corr + w_cmd*dt
        self.w_corr = gam*e + dlt*self.w_corr
        if np.isfinite(yawspeed) and abs(yawspeed) > 1e-7:
            self.w_corr -= self.w_corr.dot(yaw_axis)*yaw_axis
        self.w_cmd = w_cmd
        self.q_ref = qnorm(qmul(self.q_ref, qaxang(dphi)))

    def update(self, q):
        qd = self.q_ref
        # atitude reduzida: prioriza roll/pitch sobre yaw
        ez, ezd = qzaxis(q), qzaxis(qd)
        qd_red = qfromvecs(ez, ezd)
        if abs(qd_red[1]) > 1-1e-5 or abs(qd_red[2]) > 1-1e-5:
            qd_red = qd
        else:
            qd_red = qmul(qd_red, q)
        # componente de yaw restante, escalada por yaw_w
        dyaw = qcanon(qmul(qinv(qd_red), qd))
        w0, z3 = np.clip(dyaw[0], -1, 1), np.clip(dyaw[3], -1, 1)
        qd = qmul(qd_red, [np.cos(self.yaw_w*np.arccos(w0)), 0, 0,
                           np.sin(self.yaw_w*np.arcsin(z3))])
        # lei de controle: erro em quaternio -> taxa desejada
        qe = qmul(qinv(q), qd)
        eq = 2*qcanon(qe)[1:]
        rate = eq*self.kp
        # feedforward do modelo de referencia (no corpo atual)
        q_rel = qmul(qinv(q), self.q_ref)
        rate = rate + qrot(q_rel, self.w_cmd)
        ff = self.ff*qrot(q_rel, self.w_corr)
        if self.ff_max > 0: ff = np.clip(ff, -self.ff_max, self.ff_max)
        rate = rate + ff
        return np.clip(rate, -self.rate_lim, self.rate_lim)

# ---------- testes ----------
if __name__ == "__main__":
    c = AttCtrl()
    I = np.r_[1.,0,0,0]
    # 1) yaw 30 graus: so o eixo z responde, atenuado por yaw_w
    c.set_setpoint(qaxang([0,0,np.deg2rad(30)])); print("yaw 30:", c.update(I))
    # 2) roll 10 graus: resposta so em x, ganho cheio ~ kp*2*sin(5deg)
    c.set_setpoint(qaxang([np.deg2rad(10),0,0]));  print("roll 10:", c.update(I))
    # 3) modelo de referencia: q_ref converge para o degrau sem overshoot
    c2 = AttCtrl(wn=10.0); c2.set_setpoint(I)
    qd = qaxang([0, np.deg2rad(40), 0]); ang=[]
    for _ in range(200):
        c2.set_setpoint(qd, dt=0.005)
        ang.append(np.rad2deg(2*np.arcsin(c2.q_ref[2])))
    print("q_ref pitch: max=%.3f final=%.3f (alvo 40)" % (max(ang), ang[-1]))