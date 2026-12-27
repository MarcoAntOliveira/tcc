import numpy as np

R_EARTH = 6371000.0   # esfera; para WGS-84 troque o raio por N(lat)

def qmul(a, b):
    w1,x1,y1,z1 = a; w2,x2,y2,z2 = b
    return np.array([w1*w2 - x1*x2 - y1*y2 - z1*z2,
                     w1*x2 + x1*w2 + y1*z2 - z1*y2,
                     w1*y2 - x1*z2 + y1*w2 + z1*x2,
                     w1*z2 + x1*y2 - y1*x2 + z1*w2])
def qinv(q): return q*np.array([1,-1,-1,-1])/np.dot(q,q)
def qrot(q, v): return qmul(qmul(q, np.r_[0, v]), qinv(q))[1:]
def qx(a): return np.array([np.cos(a/2), np.sin(a/2), 0, 0])
def qz(a): return np.array([np.cos(a/2), 0, 0, np.sin(a/2)])

def ecef(lat, lon):                       # lat/lon em rad -> vetor na esfera
    return R_EARTH*np.array([np.cos(lat)*np.cos(lon), np.cos(lat)*np.sin(lon), np.sin(lat)])

class NavRelativeQ:
    def set_home(self, lat1e7, lon1e7):
        self.lat0, self.lon0 = np.deg2rad(lat1e7*1e-7), np.deg2rad(lon1e7*1e-7)
        # quaternio que leva ENU local -> ECEF
        self.q = qmul(qz(self.lon0 + np.pi/2), qx(np.pi/2 - self.lat0))
        self.p0 = ecef(self.lat0, self.lon0)

    def to_m(self, lat1e7, lon1e7):       # devolve (leste, norte, cima)
        p = ecef(np.deg2rad(lat1e7*1e-7), np.deg2rad(lon1e7*1e-7))
        return qrot(qinv(self.q), p - self.p0)

class NavFlat:                            # versao original, com cos corrigido
    def set_home(self, lat, lon):
        self.h = (lat, lon)
        self.lat_to_m = 1852*60*1e-7
        self.lon_to_m = self.lat_to_m*np.cos(np.deg2rad(abs(lat*1e-7)))
    def to_m(self, lat, lon):
        return np.array([(lon-self.h[1])*self.lon_to_m, (lat-self.h[0])*self.lat_to_m])

if __name__ == "__main__":
    home = (int(-23.5505e7), int(-46.6333e7))
    a, b = NavRelativeQ(), NavFlat(); a.set_home(*home); b.set_home(*home)
    for nome, dlat, dlon in [("~1 km", 0.005, 0.005), ("~15 km", 0.08, 0.1),
                             ("~100 km", 0.5, 0.7), ("~600 km", 3.0, 4.0)]:
        pt = (home[0]+int(dlat*1e7), home[1]+int(dlon*1e7))
        ea, eb = a.to_m(*pt), b.to_m(*pt)
        print(f"{nome:8s} quat E,N = {ea[0]:11.1f},{ea[1]:11.1f}  plano = {eb[0]:11.1f},{eb[1]:11.1f}  dif = {np.linalg.norm(ea[:2]-eb):8.1f} m")
    # cruzando 180 graus: so o quaternio acerta
    h2 = (0, int(179.9999e7)); a.set_home(*h2); b.set_home(*h2)
    pt = (0, int(-179.9999e7))
    print("antimeridiano  quat:", np.round(a.to_m(*pt)[:2],1), " plano:", np.round(b.to_m(*pt),1))
    # sanidade: home -> (0,0)
    print("home:", np.round(NavRelativeQ.to_m(a, *h2),6))