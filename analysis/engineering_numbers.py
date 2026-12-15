import math, json
import numpy as np
g=9.81; rho=1026; m=6.656; W=m*g
print("W",W)
V=m/rho; print("disp L",V*1e3)
L,B,T=0.565,0.170,0.0921
Awp=0.091/rho*1e3  # m2 per... 91 g/mm
Awp=(0.091/rho)/1e-3; print("Awp m2",Awp,"Cwp",Awp/(L*B))
Cb=V/(L*B*T); print("Cb",Cb)
print("reserve incl ducts",(12.85e-3-V)/V,"excl",(11.85e-3-V)/V)
print("band", (6.98-m)/0.091, (m-5.64)/0.091)
Cwp=Awp/(L*B)
KB=T/3*(2.5-Cb/Cwp); I=Cwp**2*L*B**3/12; BM=I/V
print("KB",KB*1e3,"BM",BM*1e3,"BMbox",L*B**3/12/V*1e3,"GM",(KB+BM-0.0643)*1e3)
print("RM max",W*0.01924, W*0.02059)
# GZ integrals
gz=json.load(open('/mnt/project-files/ms60-sim/gz_table.json'))
for k in gz:
  a=np.array(sorted(int(x) for x in gz[k])); v=np.array([gz[k][str(x)] for x in a])/1e3
  E=W*np.trapezoid(v,np.radians(a)); print(k,"energy 0-180 J",E, "0-40",W*np.trapezoid(v[a<=40],np.radians(a[a<=40])))
# roll
Ixx=m*(0.170**2+0.172**2)/12; Ie=Ixx*1.3; kxx=math.sqrt(Ie/m)
print("Ixx",Ixx,"Ie",Ie,"k",kxx,"Troll",2*math.pi*kxx/math.sqrt(g*0.0188))
GMinv=1.62e-3/math.sin(math.radians(5)); print("GMinv",GMinv,"tau",math.sqrt(Ie/(W*GMinv)))
# inclining
for d in (0.10,0.12):
  print("incl d",d,math.degrees(math.atan(0.05*d/(m*0.0188))),math.degrees(math.atan(0.05*d/(m*0.016))))
# wind
rhoa=1.2
for U in (6,):
  q=0.5*rhoa*U**2; Alat=0.605*0.080+0.177*0.006; F=1.1*q*Alat
  lever=(0.0921+0.040)-0.0921/2; M=F*lever; hz=M/W
  print("wind q",q,"Alat",Alat,"F",F,"lever",lever,"M",M,"heel arm mm",hz*1e3,"heel deg",math.degrees(math.asin(hz/0.0188)))
  Aul=0.565*0.0921*0.9; v=math.sqrt(2*F/(rho*1.0*Aul)); print("leeway",v,"crab",math.degrees(math.atan(v/0.4)))
  Af=0.17*0.08; print("head F",1.0*q*Af)
# resistance
nu=0.78e-6; v=0.4
Re=v*L/nu; Cf=0.075/(math.log10(Re)-2)**2; S=L*(2*T+B)*0.92
Rf=0.5*rho*v*v*S*Cf; print("Re",Re,"Cf",Cf,"S",S,"Rf",Rf,"Rf*1.3",Rf*1.3,"Fn",v/math.sqrt(g*L))
for P in (2.3,4,8):
  vv=0.4*(P/2.3)**(1/3); print("P",P,"v",vv,"drag",0.5*(vv/0.4)**2)
# jet
A=math.pi*0.02**2; Tt=0.25
a=rho*A; vj=(a*v+math.sqrt((a*v)**2+4*a*Tt))/(2*a); Q=A*vj; mdot=rho*Q
Pjet=0.5*mdot*(vj**2-v**2); q=0.5*rho*vj**2; Ploss=2.2*q*Q
ReD=vj*0.04/nu; f=0.316/ReD**0.25; Kf=f*0.5/0.04; Pf=Kf*q*Q
Ph=Pjet+Ploss+Pf
print("vj",vj,"Q L/s",Q*1e3,"Pjet",Pjet,"Ploss",Ploss,"ReD",ReD,"f",f,"Kf",Kf,"Pf",Pf,"Phyd",Ph,"eta_chain",Ph/1.15,"Peff",Tt*v)
print("prop eff overall",0.5*0.4/2.3)
# cavitation
pv=5.6e3; h=0.062
for rpm in (3300,5000):
  vt=math.pi*0.038*rpm/60; s=(101325+rho*g*h-pv)/(0.5*rho*(vt**2+vj**2)); print("rpm",rpm,"tip",vt,"sigma",s)
print("rpm at 1.15W", 5000*(1.15/4)**(1/3))
# KE
print("KE .4",0.5*m*.16,"KE .5",0.5*m*.25,"drop",m*g)
# yaw
Izz=m*(0.605**2+0.17**2)/12; Ie_z=Izz*1.5
Tf=0.25*(4/1.15)**(2/3); Mz=(Tf+0.67)*0.044
k=rho*1.0*T*(L/2)**4/4; w=math.sqrt(Mz/k)
print("Izz",Izz,"Ie",Ie_z,"Tf4W",Tf,"Mz",Mz,"alpha deg/s2",math.degrees(Mz/Ie_z),"steady yaw deg/s",math.degrees(w),"R at 30",0.4/math.radians(30))
# seal
cord=2.4;dep=1.97;wid=3.6
print("squeeze",(cord-dep)/cord,"fill",math.pi*1.2**2/(dep*wid),"seal load",0.6*2498,0.9*2498,"margin",2800/2248,2800/1499)
print("vac lid force",30e3*0.565*0.17,"thermal",101.325*(343.15/298.15)-101.325)
print("keel bar",68.6*7.64,"bolt preload",3.5/(0.2*0.005),"stress",3.5/(0.2*0.005)/14.2)
# divider plate
Ef=20e9;tf=0.5e-3;d=2.5e-3;D=Ef*tf*d*d/2;b=0.14;qq=30e3
print("D",D,"defl mm",5*qq*b**4/(384*D)*1e3,"sigma MPa",qq*b*b/8/(tf*d)/1e6)
# electrical
print("batt Wh",12.8*12,"usable",12.8*12*.8,"Wh/kg",153.6/1.359)
load=21.6+16+0.5; print("load",load,"margin",50.3-load,(50.3-load)/load)
realload=21.6+2.3*2+0.5; print("real load",realload,(50.3-realload)/realload)
print("days",122.88/load,122.88/21.6,122.88/(0.45*24))
print("solar eff",19/0.081/1000,"ideal Dec",19*4.75,"ratio",50.3/(19*4.75),"chain",0.95*0.95*0.98*0.97)
print("Ipk charge",19/12.8,"C",19/12.8/12,"Imot",4/12.8,"Itot",(8+0.9+0.25)/12.8)
print("noon elev Dec",90-24.1-23.44,"Jun",90-24.1+23.44)
# radio
f=868.1e6;lam=3e8/f;print("lam",lam,"lam/2",lam/2,"lam/4",lam/4)
eirp=14+2.15; tx=14-(5-2.15)+0.5; print("tx cond",tx,"eirp",eirp)
N=-174+10*math.log10(125e3)+6; sens=N-12.5; print("noise",N,"sens",sens)
for grx in (2.15,5):
  maxPL=eirp+grx-0.5-sens; print("grx",grx,"maxPL",maxPL)
def tworay(PL,h1,h2): return 10**((PL+20*math.log10(h1)+20*math.log10(h2))/40)
def fs(PL): return 10**((PL-20*math.log10(f/1e6)-32.44)/20)
mp=eirp+2.15-0.5-sens
for marg in (0,10):
  P=mp-marg
  print("margin",marg,"PL",P,"FS km",fs(P),"bb m",tworay(P,0.17,0.17),"bg3 m",tworay(P,0.17,3),"bg6 m",tworay(P,0.17,6))
print("crossover",4*math.pi*0.17*0.17/lam,4*math.pi*0.17*3/lam)
print("horizon",4.12*math.sqrt(0.17),4.12*math.sqrt(3),4.12*math.sqrt(6))
print("fresnel 1km",math.sqrt(lam*1000/4),"500m",math.sqrt(lam*500/4))
def toa(PL,SF=9,BW=125e3,CR=1,pre=8,IH=0,DE=0,CRC=1):
  Ts=2**SF/BW; npay=8+max(math.ceil((8*PL-4*SF+28+16*CRC-20*IH)/(4*(SF-2*DE)))*(CR+4),0)
  return (pre+4.25)*Ts+npay*Ts, Ts
for p in (20,40,60,101,115): print("toa",p,toa(p))
print("Rb",9*125e3/2**9*0.8)
hb=toa(60)[0]; print("hb per h",12*hb,"budget",36)
# beacon
E=1.2*3.6*3600; per=0.08*30+0.3*0.4; print("beacon J",E,"per rep",per,"days",E/(per*144))
# acoustics
T_=35;S=45;D=0.1
c=1448.96+4.591*T_-5.304e-2*T_**2+2.374e-4*T_**3+1.340*(S-35)+1.630e-2*D+1.675e-7*D**2-1.025e-2*T_*(S-35)
lam_s=c/455e3; print("c",c,"lam mm",lam_s*1e3,"bw22",50.8*lam_s*1e3/22,"bw8",50.8*lam_s*1e3/8,"bw32 full",58.9*lam_s*1e3/32)
print("res cm",c*16/455e3/2*100,"rt4m ms",8/c*1e3)
for Ta in (25,35,50): print("air c",Ta,331.3+0.606*Ta)
print("air err",(331.3+.606*50)/(331.3+.606*25)-1,"rt4.5",9/346.5*1e3)
# optics
h=6.626e-34;cc=3e8;e=1.602e-19
for l in (365,445,680): print(l,h*cc/(l*1e-9)/e)
print("d2 var",(0.20/0.12)**2,"spot shift cm",16*math.tan(math.radians(5)))
# coverage
print("dist per day km",0.4*7200/1000,"turn R",0.4/math.radians(30))
# waves
for Tw,H in ((1.2,0.05),(1.5,0.08)):
  lamw=g*Tw**2/(2*math.pi); print("wave",Tw,lamw,"slope deg",math.degrees(math.pi*H/lamw))
