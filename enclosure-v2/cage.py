"""N-1 cage v2 for the custom flight computer board. Units mm. Needs cadquery.
Round plates on two M3 rods, battery in its own bay, board along the tube.
Axes: +Z nose, +Y the side the board faces. Board file x is mirrored: global x = -board x."""
import cadquery as cq, math, os
from cadquery import Vector as V, Location, Plane
BOARD=os.environ.get("BOARD","../pcb/n1-flight-computer.step")
# ---------- parameters ----------
R=18.8                              # cage radius
BW,BL,BT=32.0,61.0,1.6              # board
CT,CW,CL=10.0,34.0,50.0             # 103450 cell
PT,PW=CT+.8,CW+.6                   # battery pocket
SH=.6                               # battery shifted away from the board
DIV=.8                              # wall between battery and board
TAIL,TP,NOSE=3.0,2.4,1.6            # plate thicknesses
ZP=54.0                             # middle plate underside
GAP=7.5                             # GPS antenna space
ZB,Z_BAT=.4,1.8                     # board tail edge, battery tail end
PATCH=(18.6,18.6,7.1); PY=-6.0      # GPS antenna
RODS=[(12.7,-9.0),(-12.7,-9.0)]
Y1=PT/2-SH; Y0=Y1-PT; YB=Y1+DIV+.4; YC=(Y0+Y1)/2; Z_N=ZP+TP+GAP; YF=YB+BT
EDGE=14.75                          # plates touch the board only outside this
def box(x0,x1,y0,y1,z0,z1): return cq.Workplane("XY").box(x1-x0,y1-y0,z1-z0,centered=False).translate((x0,y0,z0))
def cyl(x,y,z0,z1,r): return cq.Workplane("XY").circle(r).extrude(z1-z0).translate((x,y,z0))
def b(cx,cy,w,l,z0,h,f=0):
    k=cq.Workplane("XY").box(w,l,h,centered=(True,True,False)).translate((cx,cy,z0)); return k.edges("|Z").fillet(f) if f else k
def hexa(x,y,z,h,af): return cq.Workplane("XY").polygon(6,af/math.cos(math.pi/6)).extrude(h).translate((x,y,z))
def rnd(k): return k.intersect(cyl(0,0,-20,120,R))
def plate(z0,z1):
    k=cyl(0,0,z0,z1,R)
    for x,y in RODS: k=k.cut(cyl(x,y,z0-1,z1+1,1.65))
    return k
def notch(z0,z1): return box(-BW/2-.15,BW/2+.15,YB-.1,YF+.1,z0,z1).union(box(-EDGE,EDGE,YB-.1,R+1,z0,z1))
# ---------- printed parts ----------
def tail_plate():
    k=plate(-TAIL,0)
    shoe=box(-BW/2-1.1,BW/2+1.1,YB-.35,YF+1.1,-.1,3).cut(notch(0,4)); k=k.union(rnd(shoe))
    k=k.cut(box(-13.6,-2.0,YF-1.4,10.8,-TAIL-1,.01).edges("|Z").fillet(1))          # microSD card
    k=k.cut(box(3.5,15.9,YF-1.75,YF+5.0,-TAIL-1,-.4).edges("|Z").fillet(1)).cut(box(15.6,20,8.2,YF+5.0,-TAIL-1,-.4)).cut(box(5,14.4,YF-.05,YF+3.7,-1,.01))   # USB-C plug
    k=k.cut(box(-.1,3.1,.4,11.4,-1.75,.01)).cut(box(-.1,4.9,YF+.15,11.4,-1.75,.01))                                          # battery wire trough
    k=k.cut(cyl(-1.0,13.6,-TAIL-1,1,1.7))                    # LoRa cable and its plug
    for s in(-1,1):
        k=k.union(b(s*13.6,YC,5.6,PT-.4,-.05,Z_BAT-.1+.05,1.2).cut(box(-20,20,YC-2,YC+2,-.0,3)))   # battery stops, also centre the bay
    for x,y in RODS: k=k.cut(hexa(x,y,-TAIL-.01,1.41,5.8))
    return k
TABS=[(s*16.35,Y0-.65) for s in(-1,1)]
def battery_bay():
    k=rnd(box(-PW/2-3,PW/2+3,Y0-1.3,Y1+DIV,.02,ZP-.02)).cut(b(0,YC,PW,PT,-1,ZP+2,1.4)).cut(box(-PW/2+1.9,PW/2-1.9,-20,YC,-1,ZP+1))
    for x,y in TABS: k=k.union(rnd(b(x,y,1.5,1.2,ZP-1,2.2)))
    return k
def middle_plate():
    k=plate(ZP,ZP+TP).cut(notch(ZP-1,ZP+TP+1))
    for x,y in TABS: k=k.cut(b(x,y,1.8,1.5,ZP-1,2.4))
    w=PATCH[0]
    rim=b(0,PY,w+2.4,w+2.4,ZP+TP-.1,1.6).cut(b(0,PY,w+.4,w+.4,ZP+TP,3)).cut(box(-6,6,-20,20,ZP+TP,ZP+9)).cut(box(-20,20,PY-5.9,PY+5.1,ZP+TP,ZP+9)).cut(box(-20,20,4.75,20,ZP+TP,ZP+9)).cut(box(6,20,PY-1.4,20,ZP+TP,ZP+9))
    k=k.union(rnd(rim))
    for x,y in RODS: k=k.cut(cyl(x,y,ZP+TP,ZP+9,3.4))
    return k
def nose_plate():
    k=plate(Z_N,Z_N+NOSE).cut(b(0,PY,PATCH[0]-2.4,PATCH[1]-2.4,Z_N-1,9,2))
    for s in(-1,1): k=k.union(box(*sorted((s*(EDGE-.9),s*(BW/2-.1))),YB-.3,YF+.5,ZB+BL+.1,Z_N+.1))      # board stops
    return rnd(k)
PRINTED=[("Tail_plate",tail_plate,(.55,.68,.55)),("Battery_bay",battery_bay,(.38,.26,.18)),("Middle_plate",middle_plate,(.86,.75,.55)),("Nose_plate",nose_plate,(.93,.88,.5))]
# ---------- hardware ----------
def hardware():
    o=[]
    for i,(x,y) in enumerate(RODS,1):
        o.append((f"M3_rod_{i}",cyl(x,y,-TAIL-1.0,Z_N+NOSE+2.8,1.48)))
        for n,z in(("tail",-TAIL-1.0),("middle",ZP+TP),("inner",Z_N-2.4),("nose",Z_N+NOSE)):
            k=hexa(x,y,z,2.4,5.5).cut(cyl(x,y,z-1,z+4,1.49)); o.append((f"M3_nut_{n}_{i}",k.intersect(cyl(x,y,z,z+2.4,3.05))))
    return o
# ---------- electronics ----------
BLOC=Location(Plane(origin=(0,YB,ZB+BL),xDir=(-1,0,0),normal=(0,1,0)))
PAL=[("ESP32","ESP32"),("LLCC68","LoRa"),("ublox","GPS"),("USB","USB"),("microSD","SD"),("JST","JST"),("MLT","BZ"),("SW_","SW"),("SW2","SW")]
METAL=(.78,.79,.8); BLK=(.1,.1,.11); GRN=(.05,.36,.2)
def board():
    out=[]; n=0
    for s,name,l,c in cq.Assembly.importStep(BOARD):
        nm=name.split("/",1)[-1].replace("=>[0:1:1:22]","PCB"); g=s.moved(BLOC*l); z=s.moved(l).BoundingBox()
        if nm=="PCB": col=GRN
        elif nm.startswith(("ESP32","DL-LLCC68","ublox")): col=METAL if z.zmin>2 else (BLK if nm.startswith("ESP32") else (.1,.45,.2))
        elif nm.startswith(("USB","microSD")): col=METAL
        elif nm.startswith("JST"): col=(.95,.94,.9)
        elif nm[0]=="C" and nm[1:].isdigit(): col=(.72,.58,.4)
        elif nm.startswith(("J3","J4")): col=(.85,.67,.25)
        else: col=BLK
        n+=1; out.append((f"{nm.split('/')[0].replace('-','_')}_{n}",g,col))
    return out
def battery():
    y=YC; return [("Cell_103450",b(0,y,CW,CT,Z_BAT+2,CL-2,1.5),(.9,.72,.15)),("Protection_board_tape",b(0,y,CW-1,CT-1,Z_BAT,2,1.3),(.8,.5,.1))]
def patch():
    w,l,h=PATCH; z=ZP+TP
    return [("GPS_antenna_base",b(0,PY,w,l,z,2),METAL),("GPS_antenna_ceramic",b(0,PY,w,l,z+2,h-2.05,.4),(.8,.72,.55)),("GPS_antenna_patch",b(0,PY,13,13,z+h-.05,.05,.8),METAL)]
def plugs():
    x=9.1; k=box(x-2.9,x+2.9,YF+1.0,YF+5.5,14.0,15.95)
    u=lambda X,Z: cyl(0,0,0,1.25,1.6).translate((0,0,0)).val().moved(Location(Plane(origin=(X,YF+1.3,Z),xDir=(-1,0,0),normal=(0,1,0))))
    return [("Battery_plug_PH",k,(.96,.95,.92)),("GPS_uFL_plug",cq.Workplane(obj=u(12.2,ZB+BL-22.55)),(.85,.67,.25)),("LoRa_uFL_plug",cq.Workplane(obj=u(1.7,ZB+BL-50.45)),(.85,.67,.25))]
def rounded(pts,r=1.2):
    P=[V(*q) for q in pts]; e=[]; cur=P[0]
    for a,p,c in zip(P,P[1:],P[2:]):
        d1,d2=a-p,c-p; l1,l2=d1.Length,d2.Length; d1,d2=d1.normalized(),d2.normalized(); an=d1.getAngle(d2)
        if an>math.pi-.03: continue
        t=min(r/math.tan(an/2),.45*l1,.45*l2); s,q=p+d1*t,p+d2*t; rr=t*math.tan(an/2); bis=(d1+d2).normalized(); m=p+bis*(rr/math.sin(an/2)-rr)
        if (s-cur).Length>1e-4: e.append(cq.Edge.makeLine(cur,s))
        e.append(cq.Edge.makeThreePointArc(s,m,q)); cur=q
    e.append(cq.Edge.makeLine(cur,P[-1])); return cq.Wire.assembleEdges(e)
yw=YF+3.2; gz=ZB+BL-22.55; lz=ZB+BL-50.45
WIRES=[("Battery_plus",(.85,.1,.1),1.3,[(10.1,yw,14.1),(10.1,yw,12.2),(7.0,11.9,9.4),(4.15,10.7,7.4),(4.05,10.5,1.4),(.75,10.3,-.95),(.75,4.0,-.95),(.75,1.5,.9),(.75,-2.1,.9),(9,-2.1,.95),(9,-2.1,Z_BAT+.2)]),
 ("Battery_minus",(.08,.08,.08),1.3,[(8.1,yw,14.1),(8.1,yw-.6,12.6),(6.0,10.3,11.0),(4.1,9.1,9.4),(4.05,9.0,1.4),(2.35,8.7,-.95),(2.35,4.0,-.95),(2.35,1.5,.9),(3.4,-.2,.9),(9,-.2,.95),(9,-.2,Z_BAT+.2)]),
 ("GPS_coax",(.3,.3,.32),1.13,[(12.3,YF+1.95,gz+1.5),(12.9,YF+2.0,gz+3.4),(13.0,YF+2.0,ZB+BL-2),(12.6,YF+1.0,ZB+BL+1.6),(11.2,5.2,ZB+BL+1.3),(10.2,3.2,ZP+TP+1.3),(9.2,2.0,ZP+TP+1.3)]),
 ("LoRa_antenna_cable",(.3,.3,.32),1.13,[(1.3,YF+1.95,lz-1.5),(.2,YF+2.6,lz-3.4),(-1.0,13.4,lz-7.2),(-1.0,13.6,-TAIL-8)])]
def wires():
    o=[]
    for n,c,d,p in WIRES:
        w=rounded(p); o.append((n,cq.Workplane(Plane(origin=p[0],normal=w.tangentAt(0))).circle(d/2).sweep(cq.Workplane(obj=w)),c,w.Length(),d,w))
    return o
