import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.integrate import solve_ivp
# --- Rev D dossier GZ anchors (mm) ---
GZI={0:0,5:1.64,15:4.88,30:9.55,45:13.6,60:16.75,75:18.85,85:19.24,95:18.95,110:17.0,125:13.9,140:10.3,150:8.1,165:4.72,175:1.62,180:0}
GZF={0:0,5:1.85,15:5.45,30:10.7,45:15.25,60:18.9,75:20.59,90:20.05,105:18.3,120:15.5,135:11.7,150:7.7,165:4.01,175:1.40,180:0}
def mk(d):
    a=np.array(sorted(d));g=np.array([d[k] for k in a]);return PchipInterpolator(a,g)
fi,ff=mk(GZI),mk(GZF)
ang=np.arange(0,180.01,0.1)
out={}
for nm,f,gm in(('intact',fi,18.8),('flooded',ff,21.2)):
    g=f(ang); slope=float(f(5))/np.sin(np.radians(5))
    pos=ang[(g>0)]; i=np.argmax(g)
    m=(ang>=15)&(ang<=165)
    print(f"{nm}: GM(slope@0)={slope:.1f} mm (spec {gm}) | max GZ {g[i]:.2f} mm @ {ang[i]:.1f} deg | GZ>0 over {pos[pos>=5].min():.0f}-{pos[pos<=175].max():.0f} | min15-165 {g[m].min():.2f} mm")
    out[nm]={int(k):round(float(f(k)),2) for k in range(0,181,5)}
import json; json.dump(out,open('/tmp/ms60work/gz_table.json','w'))
# --- roll dynamics ---
M=6.656; g0=9.81; W=M*g0
Ixx=M*(0.170**2+0.172**2)/12; Ia=Ixx*1.30  # +30% added mass in roll
def run(f,zeta,phi0=178.0,T=6):
    k=W*1e-3*float(f.derivative()(0))*180/np.pi /1  # N*m/rad from slope (mm/deg->m/rad)
    wn=np.sqrt(k/Ia); c=2*zeta*Ia*wn
    def rhs(t,y):
        p=np.degrees(y[0]); s=np.sign(p); gz=s*float(f(min(abs(p),180)))
        return [y[1],(-W*gz*1e-3 - c*y[1])/Ia]
    sol=solve_ivp(rhs,[0,T],[np.radians(phi0),0],max_step=0.002)
    p=np.degrees(sol.y[0]); t=sol.t
    t10=t[np.argmax(np.abs(p)<10)] if (np.abs(p)<10).any() else None
    out=np.abs(p)>5; ts=t[np.where(out)[0][-1]+1] if out.any() and np.where(out)[0][-1]+1<len(t) else None
    return wn,c,t10,ts,np.abs(p[t>t10]).max() if t10 else None
for zeta in (0.15,0.25,0.35,0.5):
    for nm,f in(('intact',fi),('flooded',ff)):
        wn,c,t10,ts,ov=run(f,zeta)
        print(f"zeta {zeta} {nm}: wn {wn:.2f} rad/s (T {2*np.pi/wn:.2f}s) c={c:.4f} N*m*s | 178->|phi|<10 at {t10:.2f}s, settled +-5 at {ts:.2f}s, overshoot {ov:.1f}")
print("Ixx",round(Ixx,4),"I_eff",round(Ia,4))
# --- sonar stop-in-time ---
m=6.66; Trev=2*0.67; kD=0.50/0.40**2   # drag: 2x0.25N thrust balances drag at 0.40 m/s
def stop(v0,dt=1e-5):
    x=0;v=v0;t=0
    while t<0.15: x+=v*dt;t+=dt                       # 2 pings + 20 ms compute (motor still driving)
    while t<0.45: v-=kD*v*v/m*dt;x+=v*dt;t+=dt        # 0.30 s ESC active brake / reverse spin-up: drag only
    while v>0: v-=(Trev+kD*v*v)/m*dt;x+=v*dt;t+=dt    # full 2x0.67 N reverse + drag
    return x,t
for v0,rng,lab in((0.40,(0.84,1.62),'15-30+ cm'),(0.30,(0.63,),'12 cm')):
    x,t=stop(v0); print(f"v0 {v0}: travel {x:.3f} m in {t:.2f}s, +0.10 margin = {x+0.10:.3f} m; usable range {rng} @ {lab} -> fits: {all(x+0.10<r for r in rng)}")
th_lo=np.radians(3+3.9); th_hi=np.radians(3-3.9)
for d in (0.12,0.15,0.20,0.30):
    sub=0.0306; bed=(d-sub)/np.tan(th_lo); srf=sub/np.tan(-th_hi)
    print(f"depth {d*100:.0f} cm: bed hit {bed:.2f} m, surface hit {srf:.2f} m, usable 85% {0.85*min(bed,srf):.2f} m")
