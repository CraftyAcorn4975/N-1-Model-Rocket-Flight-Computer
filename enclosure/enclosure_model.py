"""N-1 flight computer: electronics, wiring and printed cage. Units mm.
Axes: +Z nose, +Y = side the ESP32 faces. "plan x" is mirrored to global x by M()."""
import cadquery as cq, math
from cadquery import Vector as V, Location, Plane
# ---------------- parameters ----------------
R      = 18.6     # cage radius
T_AFT  = 1.6
BAY    = 52.8     # bay length (battery 50.8 + leads; ESP32 51.8)
T_DECK = 1.6; STAND = 1.8; T_PCB = 1.2; GAP_TOP = 1.6; T_CAP = 1.2
BAT    = (31.75, 7.62, 50.8)
ESP    = (28.3, 51.8, 1.6)
ANT    = (25.0, 25.0, 8.0)
MPU    = (26.2, 15.6); BME = (15.3, 11.5); GPS = (26.0, 36.0); SD = (18.0, 20.0)
YA0, YA1 = 2.6, 3.8        # divider battery/ESP32
YB0, YB1 = -6.8, -5.6      # divider battery/GPS
Y_ESP  = 8.2               # ESP32 pcb underside
Y_GPS  = -7.6; Y_SD = -11.9
Z_ESP, Z_BAT, Z_GPS, Z_SD = 0.4, 1.7, 16.3, 5.4
Z_DECK = BAY; Z_BRD = BAY+T_DECK+STAND; Z_CAP = Z_BRD+T_PCB+GAP_TOP; Z_ANT = Z_CAP+T_CAP
SCREWS = [(15.6,5.2),(-15.6,5.2),(14.9,-7.9),(-14.9,-7.9)]
MPU_Y = -12.2+MPU[1]/2+0.05; BME_Y = 4.2+BME[1]/2
PIN0 = 9.5                 # first header pin above USB edge of board
def box(x0,x1,y0,y1,z0,z1):
    return cq.Workplane("XY").box(x1-x0,y1-y0,z1-z0,centered=False).translate((x0,y0,z0))
def cyl(x,y,z0,z1,r): return cq.Workplane("XY").circle(r).extrude(z1-z0).translate((x,y,z0))
def M(x): return -x
C=dict(pcb_blue=(.05,.16,.42),pcb_black=(.07,.07,.08),pcb_purple=(.28,.09,.42),steel=(.75,.76,.78),gold=(.85,.67,.25),
 black=(.08,.08,.08),white=(.95,.95,.95),cer=(.80,.72,.55),tan=(.75,.62,.42),red=(.85,.1,.1),yellow=(.95,.8,.1),green=(.1,.62,.2),
 blue=(.1,.3,.85),orange=(.95,.5,.08),purple=(.55,.2,.7),grey=(.5,.5,.52),brown=(.45,.27,.13),lipo=(.72,.74,.78),kapton=(.85,.55,.1),
 cage=(.93,.42,.1),cyan=(.1,.7,.75),pink=(.95,.5,.7))
def col(n,a=1): return cq.Color(*C[n],a)
class Part:
    """local frame: board in XY, components up. Collected by colour."""
    def __init__(s,name): s.name=name; s.g={}
    def add(s,label,colour,wp):
        s.g.setdefault((label,colour),[]).extend(wp.vals() if isinstance(wp,cq.Workplane) else [wp])
    def asm(s,loc):
        a=cq.Assembly(name=s.name,loc=loc)
        L=[l for l,_ in s.g]
        for (l,c),v in s.g.items(): a.add(v[0] if len(v)==1 else cq.Compound.makeCompound(v),name=f"{s.name}_{l}"+(f"_{c}" if L.count(l)>1 else ""),color=col(c))
        return a
    def solids(s,loc):
        return [(f"{s.name}/{l}",x.moved(loc)) for (l,c),v in s.g.items() if l!="silkscreen" for w in v for x in w.Solids()]
def b(cx,cy,w,l,z0,h,fz=0,top=0):
    p=cq.Workplane("XY").box(w,l,h,centered=(True,True,False)).translate((cx,cy,z0))
    if fz: p=p.edges("|Z").fillet(fz)
    if top: p=p.faces(">Z").edges().fillet(top)
    return p
def pads(p,pts,t,drill=.5,ring=.85):
    for x,y in pts: p.add("pads","gold",cq.Workplane("XY").circle(ring).circle(drill).extrude(t+.06).translate((x,y,-.03)))
def pcb(p,w,l,t,colour,holes,pts,r=.8,hr=1.5):
    k=cq.Workplane("XY").box(w,l,t,centered=(True,False,False))
    if r: k=k.edges("|Z").fillet(r)
    if holes: k=k.cut(cq.Workplane("XY").pushPoints(holes).circle(hr).extrude(t))
    if pts: k=k.cut(cq.Workplane("XY").pushPoints(pts).circle(.85).extrude(t))
    p.add("pcb",colour,k)
def txt(p,s,x,y,z,size=1.1,rot=0,colour="white"):
    t=cq.Workplane("XY").text(s,size,.04,combine=False).rotate((0,0,0),(0,0,1),rot).translate((x,y,z)); p.add("silkscreen",colour,t)
def rc(p,x,y,z,rot=0,c="tan"):
    w,l=(1.0,.5) if not rot else (.5,1.0)
    p.add("passives",c,b(x,y,w*.6 if not rot else w,l if not rot else l*.6,z,.45))
    d=.4
    for s in(-1,1): p.add("passive_ends","steel",b(x+(s*d if not rot else 0),y+(s*d if rot else 0),.2 if not rot else .5,.5 if not rot else .2,z,.47))
def ic(p,label,x,y,w,l,h,z,n,pitch,sides="x",lead=.6):
    p.add(label,"black",b(x,y,w,l,z+.05,h-.05))
    for i in range(n):
        o=(i-(n-1)/2)*pitch
        for s in(-1,1):
            if "x" in sides: p.add("ic_leads","steel",b(x+s*(w/2+lead/2),y+o,lead,pitch*.45,z,.2))
            if "y" in sides: p.add("ic_leads","steel",b(x+o,y+s*(l/2+lead/2),pitch*.45,lead,z,.2))
# ---------------- ESP32 DevKit V1 30-pin ----------------
R_PINS="3V3 GND D15 D2 D4 RX2 TX2 D5 D18 D19 D21 RX0 TX0 D22 D23".split()
L_PINS="VIN GND D13 D12 D14 D27 D26 D25 D33 D32 D35 D34 VN VP EN".split()
def esp32():
    p=Part("ESP32_DevKit_V1"); w,l,t=ESP
    H=[(sx*(w/2-2.2),y) for sx in(-1,1) for y in(2.2,l-2.2)]
    P=[(sx*12.7,PIN0+2.54*i) for sx in(-1,1) for i in range(15)]
    pcb(p,w,l,t,"pcb_black",H,P,1.0,1.4); pads(p,P,t,.42)
    for sx in(-1,1):
        s=cq.Workplane("XY").box(2.54,38.1,2.54,centered=(True,True,False)).translate((sx*12.7,PIN0+17.78,-2.54))
        s=s.cut(cq.Workplane("XY").pushPoints([q for q in P if q[0]*sx>0]).rect(.64,.64).extrude(2.54).translate((0,0,-2.54)))
        p.add("header_plastic","black",s)
    for x,y in P:
        p.add("header_pins_trimmed","gold",b(x,y,.64,.64,-4.04,4.04+t+.9))
    # WROOM-32 18 x 25.5 x 3.1, antenna end flush with board end
    y0=l-25.5
    p.add("WROOM_pcb","pcb_blue",cq.Workplane("XY").box(18,25.5,.8,centered=(True,False,False)).translate((0,y0,t)))
    p.add("WROOM_shield","steel",b(0,y0+9.65,15.8,17.6,t+.8,2.3,.6,.3))
    txt(p,"ESP32-WROOM",0,y0+12,t+3.1,1.6,0,"grey"); 
    a=[(-8,18.9),(-8,24.6),(-5.4,24.6),(-5.4,20.2),(-3.4,20.2),(-3.4,24.6),(-1.4,24.6),(-1.4,20.2),(.6,20.2),(.6,24.6),(2.6,24.6),(2.6,20.2),(4.6,20.2),(4.6,24.6),(7.8,24.6)]
    for (x1,y1),(x2,y2) in zip(a,a[1:]):
        p.add("WROOM_antenna","gold",b((x1+x2)/2,y0+(y1+y2)/2,abs(x1-x2)+.5,abs(y1-y2)+.5,t+.8,.04))
    for i in range(14):
        for s in(-1,1): p.add("WROOM_castellations","gold",b(s*8.85,y0+1.3+1.27*i,.35,.9,t,.85))
    # micro USB
    u=cq.Workplane("XZ").moveTo(-3.75,.9).lineTo(-3.75,2.7).lineTo(3.75,2.7).lineTo(3.75,.9).lineTo(2.9,0).lineTo(-2.9,0).close().extrude(-5.6)
    u=u.faces("<Y").shell(-.3).translate((0,-.8,t)); p.add("micro_USB","steel",u)
    p.add("micro_USB_tongue","black",b(0,1.7,5,3.6,t+1.3,.6))
    for s,n in((-1,"EN"),(1,"BOOT")):
        p.add("buttons","steel",b(s*7.1,4.2,3.0,4.0,t,1.5)); p.add("button_caps","black",cq.Workplane("XY").circle(.9).extrude(.5).translate((s*7.1,4.2,t+1.5)))
        txt(p,n,s*7.1,7.3,t,1.1)
    ic(p,"CP2102_USB_serial",3.6,13.8,5,5,.9,t,6,.7,"xy",.12)
    p.add("AMS1117_regulator","black",b(-4.6,13.2,3.5,6.5,t+.05,1.6)); p.add("ic_leads","steel",b(-7.0,13.2,1.3,3,t,.3))
    for o in(-2.3,0,2.3): p.add("ic_leads","steel",b(-2.3,13.2+o,1.1,.75,t,.3))
    p.add("LED_power","red",b(-8.9,18.6,1.0,1.7,t,.7)); p.add("LED_GPIO2","blue",b(8.9,18.6,1.0,1.7,t,.7))
    for x,y in((-1,9.4),(1,9.4),(3.4,9.4),(5.6,9.4),(-4,18.8),(0,18.8),(4,18.8),(6.4,18.8),(-8.6,9.4)): rc(p,x,y,t)
    for q in((0,22),(5,22),(-5,22)): rc(p,*q,t,0,"black")
    for i in range(15):
        for s,n in((1,R_PINS[i]),(-1,L_PINS[i])): txt(p,n,s*10.35,PIN0+2.54*i,t,.95)
    return p
# ---------------- NEO-6M GPS ----------------
GPS_PADS={"VCC":-3.81,"RX":-1.27,"TX":1.27,"GND":3.81}
def gps():
    p=Part("NEO6M_GPS_board"); w,l=GPS; t=T_PCB
    P=[(x,1.6) for x in GPS_PADS.values()]
    pcb(p,w,l,t,"pcb_blue",[(s*10,y) for s in(-1,1) for y in(3,33)],P); pads(p,P,t)
    for n,x in GPS_PADS.items(): txt(p,n,x,3.6,t,1.0)
    p.add("NEO6M_base","pcb_blue",b(0,18,12.2,16,t,.8)); p.add("NEO6M_shield","steel",b(0,18,11.4,14.4,t+.8,1.6,.4,.2))
    txt(p,"NEO-6M",0,18,t+2.4,1.7,0,"grey")
    for i in range(12):
        for s in(-1,1): p.add("NEO6M_castellations","gold",b(s*6.15,11.95+1.1*i,.3,.8,t,.75))
    p.add("uFL_connector","gold",cq.Workplane("XY").circle(1).circle(.7).extrude(1.2).translate((-8,32.4,t+.05)))
    p.add("uFL_base","white",b(-8,32.4,2.6,2.6,t,.35))
    p.add("backup_battery","steel",cq.Workplane("XY").circle(2.4).extrude(1.6).translate((8.9,24.5,t)))
    ic(p,"EEPROM",8.9,16.2,3,2.9,1.1,t,3,.95,"x",.4); ic(p,"regulator",-8.9,12,1.6,2.9,1.1,t,3,.95,"x",.5)
    p.add("LED_PPS","red",b(-9.5,18,.8,1.6,t,.6))
    for q in((-8.8,22),(-8.8,24),(-8.8,26),(2.5,29),(-2.5,29),(0,30.5),(8.9,12.5)): rc(p,*q,t)
    return p
def antenna():
    p=Part("GPS_patch_antenna"); w,l,h=ANT
    p.add("shield_base","steel",b(0,0,w,l,0,3.6,.6)); p.add("ceramic","cer",b(0,0,w,l,3.6,h-3.65,.6))
    p.add("patch","steel",b(0,0,19,19,h-.05,.05,1.0)); p.add("feed","gold",cq.Workplane("XY").circle(.8).extrude(.05).translate((1.8,0,h)))
    return p
# ---------------- microSD ----------------
SD_PADS={"3V3":-6.35,"CS":-3.81,"MOSI":-1.27,"CLK":1.27,"MISO":3.81,"GND":6.35}
def sd():
    p=Part("microSD_module"); w,l=SD; t=T_PCB
    P=[(x,l-1.6) for x in SD_PADS.values()]
    pcb(p,w,l,t,"pcb_blue",[],P,.5); pads(p,P,t)
    for n,x in SD_PADS.items(): txt(p,n,x,l-3.6,t,.85)
    s=b(0,7.3,14,14.6,t,1.9,.3).cut(b(0,6.5,11.4,13.2,t+.35,1.0)); p.add("socket","steel",s)
    p.add("microSD_card","black",cq.Workplane("XY").polyline([(-5.5,-7),(5.5,-7),(5.5,2),(4.7,3),(4.7,8),(-5.5,8)]).close().extrude(.75).translate((0,0,t+.45)))
    for i in range(4): rc(p,-4.5+3*i,15.4,t)
    return p
# ---------------- sensors ----------------
MPU_N="VCC GND SCL SDA EDA ECL AD0 INT NCS FSY".split(); BME_N="VCC GND SCL SDA CSB SDO".split()
def mpu():
    p=Part("MPU6500_IMU"); w,l=MPU; t=T_PCB
    P=[(-11.43+2.54*i,l-1.4) for i in range(10)]
    pcb(p,w,l,t,"pcb_purple",[(s*10.2,2.7) for s in(-1,1)],P); pads(p,P,t)
    for n,(x,y) in zip(MPU_N,P): txt(p,n,x,y-1.7,t,.8)
    p.add("MPU6500_chip","black",b(0,6.6,3,3,t,.9)); p.add("pin1_dot","white",cq.Workplane("XY").circle(.2).extrude(.02).translate((-1.1,7.7,t+.9)))
    for i in range(6):
        for s in(-1,1): p.add("chip_leads","steel",b(s*1.55,5.6+.4*i,.12,.2,t,.2))
    ic(p,"regulator",-7,7,1.6,2.9,1.1,t,3,.95,"x",.5)
    for q in((3.6,6),(3.6,8),(-3.4,6),(-3.4,8),(6,7),(0,3.6),(8,9)): rc(p,*q,t)
    p.add("LED","green",b(10,8.6,.8,1.6,t,.6))
    txt(p,"Z = NOSE",0,1.4,t,1.1)
    return p
def bme():
    p=Part("BME280_barometer"); w,l=BME; t=T_PCB
    P=[(-6.35+2.54*i,1.3) for i in range(6)]
    pcb(p,w,l,t,"pcb_purple",[(s*5.4,8.9) for s in(-1,1)],P); pads(p,P,t)
    for n,(x,y) in zip(BME_N,P): txt(p,n,x,y+1.6,t,.8)
    p.add("BME280_sensor","steel",b(0,8.2,2.5,2.5,t,.93).cut(cq.Workplane("XY").circle(.25).extrude(.3).translate((.7,8.8,t+.7))))
    for q in((-2.6,5.6),(0,5.6),(2.6,5.6),(-2.6,7.6),(2.6,7.6)): rc(p,*q,t)
    return p
def battery():
    p=Part("LiPo_battery"); w,h,l=BAT
    k=cq.Workplane("XY").box(w,h,l-2.5,centered=(True,True,False)).edges("|Z").fillet(1.6).translate((0,0,2.5)); p.add("pouch","lipo",k)
    p.add("protection_board_tape","kapton",b(0,0,w-1.5,h-1.6,0,2.5,1.2))
    return p
CONN=dict(x0=-5.,x1=8.,z0=4.9,z1=10.9,y0=-11.35,y1=-6.95)   # plan x
def connector():
    p=Part("Battery_plug_JST_PH"); c=CONN; xm=1.5
    def B(x0,x1,g=0): return box(min(M(x0),M(x1)),max(M(x0),M(x1)),c["y0"]+g,c["y1"]-g,c["z0"]+g,c["z1"]-g)
    p.add("harness_half","white",B(c["x0"],xm).edges("|X").fillet(.4)); p.add("battery_half","white",B(xm,c["x1"],.35).edges("|X").fillet(.3))
    return p
I=Location()
def frame(o,xd,n): return Location(Plane(origin=o,xDir=xd,normal=n))
PLACED=[(esp32(),frame((0,Y_ESP,Z_ESP),(-1,0,0),(0,1,0))),
 (gps(),frame((0,Y_GPS,Z_GPS),(1,0,0),(0,-1,0))),
 (sd(),frame((0,Y_SD,Z_SD),(1,0,0),(0,-1,0))),
 (antenna(),Location(V(0,0,Z_ANT))),
 (mpu(),Location(V(0,MPU_Y-MPU[1]/2,Z_BRD))),(bme(),Location(V(0,BME_Y-BME[1]/2,Z_BRD))),
 (battery(),Location(V(0,(YA0+YB1)/2,Z_BAT))),(connector(),I)]
# ---------------- wires (plan x) ----------------
def pz(i): return Z_ESP+PIN0+2.54*i
YS=4.75; YH=7.05; YL=5.0
def outward(i_z,zw): return [(15.3,YS-.05,zw),(17.0,2.9,zw),(17.4,.6,zw),(17.3,-3.6,zw)]
zp_sd=Z_SD+SD[1]-1.6; yo=Y_SD-T_PCB
def sdwire(start,zw,xp):
    return start+outward(0,zw)+[(15.2,-8.6,zw),(12.4,-10.75,zw),(7.7,-10.95,zw),(6.3,-12.4,zw),(min(xp,6.2),-12.4,zw),(xp,-13.95,zw-1.4 if zw<29 else zw-1.6),(xp,-13.95,zp_sd+1.2),(xp,yo-.1,zp_sd)]
zg=Z_GPS+1.6; yg=Y_GPS-T_PCB
bz=Z_BRD; mpx=[11.43-2.54*i for i in range(4)]; bpx=[6.35-2.54*i for i in range(4)]
mpy=MPU_Y+MPU[1]/2-1.4; bpy=BME_Y-BME[1]/2+1.3
X=lambda z:(z)
c91,c107=pz(0)-1.75,(pz(0)+pz(1))/2
W=[] # name,net,colour,dia,points,from,to
def w(n,net,c,pts,a,bb,d=1.2): W.append((n,net,c,d,pts,a,bb))
w("SD_CS","D5","orange",sdwire([(12.7,YS,pz(7))],28.0,-0+3.81),"ESP32 D5","SD CS")
w("SD_CLK","D18","yellow",sdwire([(12.7,YS,pz(8))],30.4,-1.27),"ESP32 D18","SD CLK")
w("SD_MISO","D19","purple",sdwire([(12.7,YS,pz(9))],32.8,-3.81),"ESP32 D19","SD MISO")
w("SD_3V3","3V3","red",sdwire([(12.7,YS,pz(0)),(10.6,YS+.3,pz(0)),(8.8,YH,pz(0)),(8.8,YH,pz(10.5)),(9.8,YS,pz(10.5))],(pz(10)+pz(11))/2,6.35),"ESP32 3V3","SD 3V3")
w("SD_GND","GND","black",sdwire([(12.7,YS,pz(1)),(10.5,YS+.2,pz(1)),(10.25,YH,pz(1)+.9),(10.25,YH,(pz(11)+pz(12))/2-1),(10.7,YS,(pz(11)+pz(12))/2)],(pz(11)+pz(12))/2,-6.35),"ESP32 GND (right row)","SD GND")
w("SD_MOSI","D23","green",sdwire([(12.7,YS,pz(14)),(10.6,YS+.2,pz(14)),(10.25,YH,pz(14)-.8),(10.25,YH,pz(12.5)+.8),(10.6,YS+.1,pz(12.5))],pz(12.5),1.27),"ESP32 D23","SD MOSI")
def gdown(zw): return [(15.3,YS-.05,zw),(17.0,2.9,zw),(17.4,.6,zw),(17.3,-3.6,zw)]
w("GPS_TX","RX2","cyan",[(12.7,YS,pz(5)),(5.6,YL-.2,pz(5)),(5.6,YL-.2,c91),(12,YS,c91)]+gdown(c91)+[(15.4,-8.2,c91+1),(13.2,-8.3,12.3),(1,-8.3,12.3),(-1.27,-9.0,14.2),(-1.27,yg-.35,zg-1.5),(-1.27,yg-.1,zg)],"ESP32 RX2 (GPIO16)","GPS TX")
w("GPS_RX","TX2","blue",[(12.7,YS,pz(6)),(8.4,YS,pz(6)),(7.2,YH,pz(6)-.6),(7.2,YH,c107+.9),(8.4,YS,c107),(12,YS,c107)]+gdown(c107)+[(15.4,-8.2,c107+1.4),(13.4,-8.3,13.9),(2.6,-8.4,13.9),(1.27,yg-.35,zg-1.6),(1.27,yg-.1,zg)],"ESP32 TX2 (GPIO17)","GPS RX")
def L(p): return [(-x,y,z) for x,y,z in p]
w("GPS_VCC","VIN","red",L([(12.7,YS,pz(0)),(15.2,YS-.05,pz(0)+.15),(17.0,2.9,9.95),(17.3,.6,9.95),(17.3,-3.6,9.95),(15.5,-8.8,9.95),(14.3,-10.6,11.6),(12.6,-10.75,14.6),(-2.6,-10.75,14.8),(-3.81,yg-.5,zg-.7),(-3.81,yg-.1,zg)]),"ESP32 VIN","GPS VCC")
w("GPS_GND","GND","black",L([(12.7,YS,pz(1)),(15.2,YS-.05,pz(1)+.8),(17.0,2.9,13.15),(17.3,.6,13.15),(17.3,-3.6,13.15),(15.4,-8.2,13.3),(13.2,-8.4,13.6),(5,-8.6,13.6),(3.81,yg-.35,zg-1.6),(3.81,yg-.1,zg)]),"ESP32 GND (left row)","GPS GND")
w("POWER_plus","VIN","red",L([(12.7,YS,pz(0)),(15.2,YS-.05,8.7),(16.8,3.0,8.35),(17.2,.6,8.35),(17.2,-3.4,8.35),(15.0,-7.6,7.6),(12,-9.15,6.9),(5,-9.15,6.9)]),"Battery plug +","ESP32 VIN",1.5)
w("POWER_minus","GND","black",L([(12.7,YS,pz(1)),(15.2,YS-.05,11.6),(16.8,3.0,11.55),(17.2,.6,11.55),(17.2,-3.4,11.55),(15.2,-7.6,11.3),(12.6,-8.7,9.6),(10.5,-9.15,8.9),(5,-9.15,8.9)]),"Battery plug -","ESP32 GND (left row)",1.5)
yb=(YA0+YB1)/2
w("BATTERY_plus","BAT+","red",[(8.6,yb,Z_BAT+.2),(8.6,yb-.6,.85),(8.6,-5.6,.85),(9.9,-8.9,2.6),(10.3,-9.15,5.4),(9.4,-9.15,6.9),(8,-9.15,6.9)],"Battery +","Battery plug +",1.5)
w("BATTERY_minus","BAT-","black",[(10.8,yb,Z_BAT+.2),(10.8,yb-.6,.85),(10.8,-5.4,.85),(11.35,-7.6,2.6),(11.35,-8.3,6.6),(10.6,-9.0,8.9),(8,-9.15,8.9)],"Battery -","Battery plug -",1.5)
w("SENS_3V3","3V3","red",[(12.7,YS,pz(0)),(10.6,YS+.2,pz(0)-.1),(9.2,YH,9.4),(4,YH,9.4),(4,YH,46.4),(9.1,YH-.1,47.6),(9.1,6.6,51.6),(10.6,4.0,bz-1.6),(11.43,mpy,bz-.1)],"ESP32 3V3","MPU-6500 VCC")
w("SENS_GND","GND","black",[(-12.7,YS,pz(1)),(-6,YL-.2,pz(1)),(-6,YL-.2,46.5),(-4,YH,49.2),(6,YH,49.6),(7.6,YH-.1,50.8),(8.3,4.9,bz-2.0),(8.89,mpy,bz-.1)],"ESP32 GND (left row)","MPU-6500 GND")
w("SENS_SCL","D22","yellow",[(12.7,YS,pz(13)),(7.6,YS,pz(13)),(6.35,YL-.1,pz(13)+1.4),(6.35,YL-.1,bz-2.6),(6.35,mpy,bz-.1)],"ESP32 D22","MPU-6500 SCL")
w("SENS_SDA","D21","green",[(12.7,YS,pz(10)),(4.9,YS,pz(10)),(3.81,YL-.2,pz(10)+1.3),(3.81,YL-.1,bz-2.6),(3.81,mpy,bz-.1)],"ESP32 D21","MPU-6500 SDA")
zt=Z_BRD+T_PCB
for i,(n,net,c) in enumerate((("BME_3V3","3V3","red"),("BME_GND","GND","black"),("BME_SCL","D22","yellow"),("BME_SDA","D21","green"))):
    a=(mpx[i],mpy); e=(bpx[i],bpy); f=lambda k:(a[0]+(e[0]-a[0])*k,a[1]+(e[1]-a[1])*k)
    w(n,net,c,[(*a,zt+.1),(*f(.12),zt+.72),(*f(.88),zt+.72),(*e,zt+.1)],"MPU-6500 "+["VCC","GND","SCL","SDA"][i],"BME280 "+["VCC","GND","SCL","SDA"][i])
uz=Z_GPS+32.4
w("GPS_COAX","RF","grey",[(8,yg-1.5,uz),(8,-10.75,uz+1.6),(8,-11.0,BAY+.1),(8,-14.2,Z_BRD-.6),(8,-14.4,Z_CAP+.2),(7.4,-13.6,Z_ANT+.9),(6.6,-12.45,Z_ANT+1.3)],"GPS u.FL socket","GPS antenna",1.13)
def rounded(pts,r=1.0):
    P=[V(*q) for q in pts]; e=[]; cur=P[0]
    for i in range(1,len(P)-1):
        a,p,c=P[i-1],P[i],P[i+1]; d1=(a-p); d2=(c-p); l1,l2=d1.Length,d2.Length; d1=d1.normalized(); d2=d2.normalized()
        an=d1.getAngle(d2)
        if an>math.pi-.03: continue
        t=min(r/math.tan(an/2),.45*l1,.45*l2); s=p+d1*t; q=p+d2*t; rr=t*math.tan(an/2)
        bis=(d1+d2).normalized(); ctr=p+bis*(rr/math.sin(an/2)); m=ctr-bis*rr
        if (s-cur).Length>1e-4: e.append(cq.Edge.makeLine(cur,s))
        e.append(cq.Edge.makeThreePointArc(s,m,q)); cur=q
    e.append(cq.Edge.makeLine(cur,P[-1])); return cq.Wire.assembleEdges(e)
def wires():
    o=[]
    for n,net,c,d,pts,a,bb in W:
        g=[(M(x),y,z) for x,y,z in pts]; path=rounded(g)
        t=path.tangentAt(0); s=cq.Workplane(Plane(origin=g[0],normal=t)).circle(d/2).sweep(cq.Workplane(obj=path)).val()
        o.append((n,net,c,d,path,s,a,bb))
    return o
# ---------------- printed parts ----------------
def disc(z0,z1,r=R): return cyl(0,0,z0,z1,r)
def cage():
    H=BAY; full=disc(0,H)
    k=disc(-T_AFT,0)
    solid=box(-R,R,YB0,YA1,0,H)                                    # battery box
    for s in(-1,1):
        def bx(x0,x1,*q): return box(*sorted((s*x0,s*x1)),*q)
        solid=solid.union(bx(14.45,R,YA1-.1,7.1,0,H))               # upper columns
        solid=solid.union(bx(12.2,R,-10.2,YB0+.1,0,H)).union(bx(11.35,R,-14.4,-10.1,0,H)).union(bx(8.2,11.4,-14.4,-11.4,0,H))
        for z0,z1 in((0,4.9),(47.2,H)): solid=solid.union(bx(10.3,14.5,YA1-.1,Y_ESP,z0,z1))   # ESP32 posts
    solid=solid.intersect(full); k=k.union(solid)
    k=k.cut(box(-16.2,16.2,YB1,YA0,0,H+1))
    for x in(-15.5,-4,5,12): k=k.union(box(x,x+2.5,YB1+.6,YA0-.6,-.05,1.6))   # battery stops
    k=k.cut(box(-13.25,13.25,Y_GPS-T_PCB-.3,Y_GPS+.1,Z_GPS-.1,H+1))   # GPS groove
    k=k.cut(box(-9.15,9.15,Y_SD-T_PCB-.2,Y_SD+.1,Z_SD-.1,H+1))         # SD groove
    k=k.cut(box(-7.7,7.7,-20,YB0-.05,-5,.01))                          # aft opening: card + battery plug
    k=k.cut(box(-6.5,6.5,6.8,15.4,-5,.01).edges("|Z").fillet(1.5))      # USB
    # wire windows (plan x)
    def win(x0,x1,y0,y1,z0,z1):
        nonlocal k; k=k.cut(box(*sorted((M(x0),M(x1))),y0,y1,z0,z1))
    win(16.1,20,-7,9,26.9,42.3); win(14,20,YA1,9,26.9,42.3); win(11.3,20,-11.7,YB0,26.9,42.3); win(8,12,-11.9,-10,26.9,42.3)
    for s in(1,-1):
        win(s*16.1,s*20,-7,9,5.6,15.35); win(s*14,s*20,YA1,9,5.6,15.35); win(s*11.3,s*20,-11.6,YB0,5.6,15.35)
    win(5.8,12.1,YB0-.1,YB1+.1,-.01,9)                                   # battery lead pass-through
    win(15,20,-7,-5.3,26.9,42.3); win(14.4,20,-7,-5.55,5.6,15.35); win(-14.4,-20,-7,-5.55,5.6,15.35);    win(15,20,2.7,9,26.9,42.3); win(15,20,2.7,9,5.6,15.35); win(-15,-20,2.7,9,5.6,15.35)
    for x,y in SCREWS: k=k.cut(cyl(x,y,H-6.5,H+1,.85))
    for sx in(-1,1):
        for z in(2.2,ESP[1]-2.2): k=k.cut(cq.Workplane("XZ").circle(.85).extrude(-3.6).translate((sx*(ESP[0]/2-2.2),Y_ESP-3.5,Z_ESP+z)))
    return k
def deck():
    k=disc(Z_DECK,Z_DECK+T_DECK); z=Z_DECK+T_DECK
    k=k.cut(box(M(12.2),M(-3),1.4,7.6,Z_DECK-1,z+1)).cut(box(M(10.5),M(5.5),-17,-10.2,Z_DECK-1,z+1))
    k=k.cut(box(-7.5,0,4.3,7.6,Z_DECK-1,z+1))
    m0,m1=MPU_Y-MPU[1]/2,MPU_Y+MPU[1]/2; b0,b1=BME_Y-BME[1]/2,BME_Y+BME[1]/2
    add=[]
    for s in(-1,1):
        q=lambda x0,x1,*r: box(*sorted((s*x0,s*x1)),*r)
        add+= [q(11.9,14.2,m0+.2,m0+7,z-.1,Z_BRD), q(12.5,14.2,m1-3,m1,z-.1,Z_BRD), q(6.2,8.8,b0+4.2,b1+.6,z-.1,Z_BRD)]
        add+= [q(MPU[0]/2+.15,14.2,m0+4.5,m0+7,Z_BRD-.1,zt), q(MPU[0]/2+.15,14.2,m1-3,m1,Z_BRD-.1,zt), q(BME[0]/2+.15,8.8,b0+4.2,b1-1,Z_BRD-.1,zt)]
    add+= [box(-3,3,m0-1.2,m0+2,z-.1,Z_BRD),box(-3,3,m0-1.2,m0-.15,Z_BRD-.1,zt),box(-3,3,b1-1.5,b1+1.2,z-.1,Z_BRD),box(-3,3,b1+.15,b1+1.2,Z_BRD-.1,zt)]
    for a in add: k=k.union(a)
    for x,y in SCREWS:
        p=cyl(x,y,z-.1,Z_CAP,1.95); p=p.cut(box(-13.3,13.3,-20,3.9,z,Z_CAP)); k=k.union(p)
    k=k.intersect(disc(Z_DECK,Z_CAP))
    for x,y in SCREWS: k=k.cut(cyl(x,y,Z_DECK-1,Z_CAP+1,1.1))
    return k
def cap():
    k=disc(Z_CAP,Z_ANT); a=ANT[0]/2+.2
    k=k.union(b(0,0,2*a+1.8,2*a+1.8,Z_ANT-.1,6.1).cut(b(0,0,2*a,2*a,Z_ANT,8)))
    m0=MPU_Y-MPU[1]/2; b1=BME_Y+BME[1]/2
    for s in(-1,1):
        k=k.union(box(*sorted((s*12.0,s*13.0)),m0+.4,m0+6,zt+.05,Z_CAP+.1)).union(box(*sorted((s*6.9,s*7.6)),b1-5,b1-.3,zt+.05,Z_CAP+.1))
    k=k.intersect(disc(zt,Z_ANT+7))
    k=k.cut(box(M(10),M(5.5),-17,-11,Z_CAP-1,Z_ANT+3))
    for x,y in SCREWS: k=k.cut(cyl(x,y,Z_CAP-1,Z_ANT+9,1.1)).cut(cyl(x,y,Z_ANT,Z_ANT+9,2.15))
    return k
def sdlock():
    z0,z1=Z_SD+SD[1]+.15,BAY-.15
    return box(-9,9,Y_SD-T_PCB,Y_SD,z0,z1).cut(box(-7.7,7.7,-20,0,z0-1,z1-2))
def screws():
    o=[]
    for i,(x,y) in enumerate(SCREWS): o.append((f"M2x12_cap_{i+1}",cyl(x,y,Z_ANT,Z_ANT+1.6,1.9).union(cyl(x,y,Z_ANT-12,Z_ANT,.84)).cut(cyl(x,y,Z_ANT+.8,Z_ANT+2,.8))))
    for sx in(-1,1):
        for z in(2.2,ESP[1]-2.2):
            f=lambda r,h,y:cq.Workplane("XZ").circle(r).extrude(-h).translate((sx*(ESP[0]/2-2.2),y,Z_ESP+z))
            o.append((f"M2x5_ESP32_{len(o)-3}",f(1.9,1.4,Y_ESP+1.6).union(f(.84,5,Y_ESP-3.4)).cut(f(.8,1,Y_ESP+2.4))))
    return o
