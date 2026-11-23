import cv2, numpy as np, sys, os
# Windows'ta Türkçe karakterli yollar (ör. Şevval) için güvenli okuma/yazma
def oku(p): return cv2.imdecode(np.fromfile(p,np.uint8),cv2.IMREAD_COLOR)
def yaz(p,img): cv2.imencode(os.path.splitext(p)[1] or '.jpg',img)[1].tofile(p)

# ------------------------------------------------------------------
# Kamera kalibrasyonu (12.11.2026, pistte A4 kağıt ile, 896x512 ZED görüntüsü)
# Kağıt yatay (29.7 cm yana, 21 cm ileri), araç eksenine ortalı, yakın kenarı tampondan 35 cm ileride.
# Görüntü pikseli -> zemin (cm): X = yana (+ sağ, 0 = araç ekseni), Y = tampondan ileri.
# Doğrulama: aynı karede şerit genişliği 67.7 cm ölçüldü, metreyle 67.5 cm.
# ------------------------------------------------------------------
KALIB_PIKSEL = np.float32([[381.7,370.7],[530.7,363.4],[574.2,420.5],[362.6,427.2]])  # uzak-sol, uzak-sağ, yakın-sağ, yakın-sol
KALIB_ZEMIN  = np.float32([[-14.85,56.0],[14.85,56.0],[14.85,35.0],[-14.85,35.0]])    # cm
KALIB_BOYUT  = (896,512)
H_ZEMIN = cv2.getPerspectiveTransform(KALIB_PIKSEL, KALIB_ZEMIN)

LANE_M = 0.675          # şerit genişliği, bant ortasından ortasına (metreyle ölçüldü)
BAKIS_CM = 40.0         # sapmanın ölçüldüğü mesafe: tampondan 40 cm ileri
# Canlı doğruluk testi (17 Kasım): araç 9,25/14,25/19,25/24,25/29,25 cm konumlarında ölçüldü (orta = 19,25).
# 12 Kasım düzeltmesi (-4,5 cm sabit) bugünkü araçta ortada 4,4 cm hata veriyordu.
# Ölçülen sapma (cm) -> gerçek sapma (cm) için 2. derece düzeltme:
DUZELTME = (0.0, 1.11682, -0.84522)   # 17 Kasim: 5 noktali canli test (arac 29 cm, bant ortasina gore)
TOPHAT = 31             # ince parlak yapılar için filtre boyutu (px); 41-51 zemin lekelerini de yakalıyor

def mask_lines(img):
    h,w=img.shape[:2]
    hls=cv2.cvtColor(img,cv2.COLOR_BGR2HLS); g=hls[:,:,1]; b=img.astype(np.int16); spread=b.max(2)-b.min(2)
    # top-hat: arka plana göre ince ve parlak yapılar (şerit çizgisi) kalır, geniş beyaz duvar/parlama gider
    th=cv2.morphologyEx(g,cv2.MORPH_TOPHAT,cv2.getStructuringElement(cv2.MORPH_RECT,(TOPHAT,TOPHAT)))
    m=((th>40)&(spread<55)).astype(np.uint8)*255   # beyaz = parlak + renksiz (turuncu kablo elenir)
    top,bot=int(h*0.58),int(h*0.90)
    roi=np.zeros_like(m); poly=np.array([[0,bot],[w,bot],[int(w*0.80),top],[int(w*0.20),top]])
    cv2.fillPoly(roi,[poly],255); m&=roi
    m=cv2.morphologyEx(m,cv2.MORPH_OPEN,np.ones((3,3),np.uint8))
    n,lab,st,_=cv2.connectedComponentsWithStats(m)
    keep=np.zeros_like(m)
    for i in range(1,n):
        x,y,ww,hh,a=st[i]
        if a>120 and hh>15: keep[lab==i]=255
    return keep,top,bot,poly

def track(m,x,top,bot):
    xs=[];ys=[];nwin=10;wh=(bot-top)//nwin
    for i in range(nwin):
        y1=bot-(i+1)*wh; yy,xx=np.nonzero(m[y1:y1+wh,max(0,x-50):x+50])
        if len(xx)>20: x=int(xx.mean())+max(0,x-50); xs+=list(xx+max(0,x-50)); ys+=list(yy+y1)
    return (np.polyfit(ys,xs,2) if len(xs)>120 and np.ptp(ys)>40 else None)

def zemine(f,top,bot,sx,sy):
    """Görüntüdeki çizgiyi (x = f(y)) zemine çevirip X = a*Y + b doğrusu oturtur (cm)."""
    yy=np.linspace(top,bot,25); xx=np.polyval(f,yy)
    p=cv2.perspectiveTransform(np.stack([xx*sx,yy*sy],1).reshape(-1,1,2).astype(np.float32),H_ZEMIN).reshape(-1,2)
    return np.polyfit(p[:,1],p[:,0],1)   # [a, b]

# --- Cizgi eslesmesi kontrolleri (18 Kasim) ---
MAX_HAM_CM = 45.0        # |ham sapma| bundan buyukse yanlis eslesme: "serit yok"
GENISLIK_MIN_CM = 52.0   # iki cizgi arasi bu araligin disindaysa cift reddedilir
GENISLIK_MAX_CM = 83.0   # (olculen normal genislik 62-68 cm)
IZ_OMUR = 15             # hafiza kac kare gecerli (15 fps'te 1 sn)
_IZ = {'merkez': None, 'genislik': None, 'yas': 0}

def serit_hafiza_sifirla():
    _IZ.update(merkez=None, genislik=None, yas=0)

def _tek_cizgi_merkez(z,half,onceki):
    """Tek cizgiden serit merkezi (a, b). Taraf: once onceki merkeze yakinlik, yoksa cizginin konumu."""
    xa=z[0]*BAKIS_CM+z[1]
    if onceki is not None:
        s=1 if abs(xa+half-onceki)<=abs(xa-half-onceki) else -1
    else:
        s=1 if xa<0 else -1              # cizgi soldaysa merkez saginda
    return z[0], z[1]+s*half

def _en_uygun_cizgi(zl,half,onceki):
    """Iki aday cizgiden onceki merkezle en tutarli olani; hafiza yoksa araca en yakin olani."""
    if onceki is None:
        return min(zl,key=lambda z:abs(z[0]*BAKIS_CM+z[1]))
    def hata(z):
        a,b=_tek_cizgi_merkez(z,half,onceki); return abs(a*BAKIS_CM+b-onceki)
    return min(zl,key=hata)

def detect(img):
    h,w=img.shape[:2]; m,top,bot,poly=mask_lines(img)
    sx,sy=KALIB_BOYUT[0]/w,KALIB_BOYUT[1]/h
    hist=cv2.GaussianBlur(m[int(h*0.72):bot].sum(0).astype(np.float32).reshape(1,-1),(41,1),0).ravel()
    peaks=[]
    for _ in range(2):
        p=int(np.argmax(hist))
        if hist[p]<255*8: break
        peaks.append(p); hist[max(0,p-120):p+120]=0
    lines=[f for f in (track(m,p,top,bot) for p in sorted(peaks)) if f is not None]
    if len(lines)==2:
        yy=np.linspace(top,bot,10); d=np.abs(np.polyval(lines[0],yy)-np.polyval(lines[1],yy))
        if d.max()<160: lines=[lines[0]]
    out=img.copy(); out[m>0]=(0,0,255)
    cv2.polylines(out,[poly],True,(80,80,80),1)
    for f in lines:
        yy=np.arange(top,bot); cv2.polylines(out,[np.stack([np.polyval(f,yy),yy],1).astype(np.int32)],False,(0,255,0),4)
    info={}
    zl=[zemine(f,top,bot,sx,sy) for f in lines]
    # Onceki karelerin hafizasi: son gecerli serit merkezi ve son olculen genislik
    _IZ['yas']+=1
    if _IZ['yas']>IZ_OMUR: _IZ['merkez']=None          # ~1 sn serit yoksa hafiza unutulur
    half=(_IZ['genislik'] or LANE_M*100)/2
    onceki=_IZ['merkez']
    gen=None
    if len(zl)==2:
        gen=abs((zl[1][0]-zl[0][0])*BAKIS_CM+zl[1][1]-zl[0][1])
        if GENISLIK_MIN_CM<=gen<=GENISLIK_MAX_CM:
            a=(zl[0][0]+zl[1][0])/2; b=(zl[0][1]+zl[1][1])/2; mode='2 cizgi'
        else:
            # Cift serit genisligine uymuyor (yan seridin cizgisi, pist kenari, engel kenari...):
            # onceki merkeze en uygun tek cizgiyi kullan.
            zl=[_en_uygun_cizgi(zl,half,onceki)]; gen=None
    if len(zl)==1:
        a,b=_tek_cizgi_merkez(zl[0],half,onceki); mode='1 cizgi'
    elif not zl: mode='serit yok'
    if zl:
        xc=a*BAKIS_CM+b                      # şerit merkezinin BAKIS_CM ilerideki yanal konumu (cm)
        if abs(xc)>MAX_HAM_CM:               # makul sinirin disi: yanlis eslesme, "serit yok" say
            zl=[]; mode='serit yok'
    if zl:
        _IZ['merkez']=xc; _IZ['yas']=0
        if mode=='2 cizgi': _IZ['genislik']=gen
        ham=-xc                              # ham sapma (cm)
        lat=float(np.polyval(DUZELTME,ham))/100.0   # (+) araç merkezin SAĞINDA, (-) SOLUNDA
        head_rad=float(np.arctan(a))         # (+) şerit ileride sağa gidiyor
        info=dict(mode=mode,lat_m=round(lat,3),head_rad=round(head_rad,4),head_deg=round(float(np.degrees(head_rad)),1))
        if gen is not None: info['genislik_cm']=round(float(gen),1)
        # şerit merkezini görüntüye geri çiz (sarı)
        Hi=np.linalg.inv(H_ZEMIN); Y=np.linspace(30,90,20)
        pts=cv2.perspectiveTransform(np.stack([a*Y+b,Y],1).reshape(-1,1,2).astype(np.float32),Hi).reshape(-1,2)
        pts[:,0]/=sx; pts[:,1]/=sy; pts=pts[(pts[:,1]>=top)&(pts[:,1]<=h)]
        if len(pts)>1: cv2.polylines(out,[pts.astype(np.int32)],False,(0,255,255),3)
    # aracın ekseni (beyaz): zeminde X=0 doğrusu
    Hi=np.linalg.inv(H_ZEMIN)
    ax=cv2.perspectiveTransform(np.float32([[[0,35]],[[0,60]]]),Hi).reshape(-1,2); ax[:,0]/=sx; ax[:,1]/=sy
    cv2.line(out,tuple(ax[0].astype(int)),tuple(ax[1].astype(int)),(255,255,255),2)
    t=mode+(f"  yanal {info['lat_m']*100:+.1f} cm  aci {info['head_deg']:+.0f} deg" if info else "")
    cv2.rectangle(out,(0,h-34),(w,h),(0,0,0),-1); cv2.putText(out,t,(8,h-9),0,0.75,(0,255,255),2)
    return out,info

if __name__=="__main__":
    ims=[]
    for f in sys.argv[2:]:
        o,info=detect(oku(f)); print(os.path.basename(f),info)
        a=cv2.resize(o,(448,256)); cv2.putText(a,os.path.basename(f)[2:7],(8,24),0,0.8,(0,255,255),2); ims.append(a)
    while len(ims)%4: ims.append(np.zeros_like(ims[0]))
    yaz(sys.argv[1],np.vstack([np.hstack(ims[i:i+4]) for i in range(0,len(ims),4)]))


# ------------------------------------------------------------------
# lane_node.py icin: Sevval'in fonksiyonu
# ------------------------------------------------------------------
def seridi_bul(goruntu):
    """Kamera karesinden serit hatasini hesaplar (kalibrasyonlu, kusbakisi).

    Girdi : goruntu -> numpy dizisi, BGR (cv_bridge 'bgr8'). BGRA gelirse de calisir.
    Cikti : (sapma_m, aci_rad, cizgi_sayisi)
            sapma_m      : arac serit merkezinden kac metre sapmis. (+) arac merkezin SAGINDA, (-) SOLUNDA
            aci_rad      : serit yonu ile arac yonu arasindaki aci, RADYAN. (+) serit ileride saga gidiyor
            cizgi_sayisi : 2 = iki cizgi, 1 = tek cizgi (merkez tahmini), 0 = serit yok
    Serit bulunamazsa (0.0, 0.0, 0) doner.
    """
    if goruntu is None:
        return 0.0, 0.0, 0
    if goruntu.ndim == 3 and goruntu.shape[2] == 4:
        goruntu = goruntu[:, :, :3]
    goruntu = np.ascontiguousarray(goruntu)
    _, info = detect(goruntu)
    if not info:
        return 0.0, 0.0, 0
    cizgi = 2 if info['mode'] == '2 cizgi' else 1
    lat, aci = float(info['lat_m']), float(info['head_rad'])
    # Tek kare filtresi: bir onceki olcumden cok farkli tek kareler (kadraja giren biri,
    # yansima) yok sayilir. Fark 3 kare ust uste surerse gercek degisim kabul edilir.
    son = _FILTRE['son']
    if son is not None and (abs(lat - son[0]) > SICRAMA_M or abs(aci - son[1]) > SICRAMA_RAD):
        _FILTRE['red'] += 1
        if _FILTRE['red'] <= MAX_RED:
            return son[0], son[1], son[2]
    _FILTRE['red'] = 0
    _FILTRE['son'] = (lat, aci, cizgi)
    return lat, aci, cizgi


SICRAMA_M = 0.05      # bir karede 5 cm'den fazla yanal sicrama supheli (0,3 m/s'de gercek kayma ~2 cm/kare)
SICRAMA_RAD = 0.21    # bir karede ~12 dereceden fazla aci sicramasi supheli
MAX_RED = 5           # en fazla 5 kare ust uste yok sayilir (15 fps'te 0,33 s)
_FILTRE = {'son': None, 'red': 0}
