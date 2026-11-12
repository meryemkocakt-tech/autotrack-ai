import cv2, numpy as np, sys, os
# Windows'ta Türkçe karakterli yollar (ör. Şevval) için güvenli okuma/yazma
def oku(p): return cv2.imdecode(np.fromfile(p,np.uint8),cv2.IMREAD_COLOR)
def yaz(p,img): cv2.imencode(os.path.splitext(p)[1] or '.jpg',img)[1].tofile(p)
LANE_M=0.55
def mask_lines(img):
    h,w=img.shape[:2]
    hls=cv2.cvtColor(img,cv2.COLOR_BGR2HLS); g=hls[:,:,1]; b=img.astype(np.int16); spread=b.max(2)-b.min(2)
    # top-hat: arka plana göre ince ve parlak yapılar (şerit çizgisi) kalır, geniş beyaz duvar/parlama gider
    th=cv2.morphologyEx(g,cv2.MORPH_TOPHAT,cv2.getStructuringElement(cv2.MORPH_RECT,(31,31)))
    m=((th>40)&(spread<55)).astype(np.uint8)*255   # beyaz = parlak + renksiz (turuncu kablo elenir)
    top,bot=int(h*0.58),int(h*0.90)
    roi=np.zeros_like(m); poly=np.array([[0,bot],[w,bot],[int(w*0.80),top],[int(w*0.20),top]])
    cv2.fillPoly(roi,[poly],255); m&=roi
    m=cv2.morphologyEx(m,cv2.MORPH_OPEN,np.ones((3,3),np.uint8))
    # çok küçük ve çok kalın lekeleri at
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
def detect(img):
    h,w=img.shape[:2]; m,top,bot,poly=mask_lines(img)
    hist=cv2.GaussianBlur(m[int(h*0.72):bot].sum(0).astype(np.float32).reshape(1,-1),(41,1),0).ravel()
    peaks=[]
    for _ in range(2):
        p=int(np.argmax(hist))
        if hist[p]<255*8: break
        peaks.append(p); hist[max(0,p-120):p+120]=0
    lines=[f for f in (track(m,p,top,bot) for p in sorted(peaks)) if f is not None]
    # aynı çizgiyi iki kez bulduysa birleştir
    if len(lines)==2:
        yy=np.linspace(top,bot,10); d=np.abs(np.polyval(lines[0],yy)-np.polyval(lines[1],yy))
        if d.max()<160: lines=[lines[0]]
    yb,yt=bot,top+25; out=img.copy(); out[m>0]=(0,0,255)
    cv2.polylines(out,[poly],True,(80,80,80),1)
    for f in lines:
        yy=np.arange(top,bot); cv2.polylines(out,[np.stack([np.polyval(f,yy),yy],1).astype(np.int32)],False,(0,255,0),4)
    info={}
    if len(lines)==2:
        xb=[np.polyval(f,yb) for f in lines]; xt=[np.polyval(f,yt) for f in lines]
        cb,ct,lp=np.mean(xb),np.mean(xt),abs(xb[1]-xb[0]); mode='2 cizgi'
    elif len(lines)==1:
        f=lines[0]; xb0=np.polyval(f,yb); lp=w*0.62   # tek çizgide şerit genişliği tahmini
        s=1 if xb0<w/2 else -1                       # çizgi soldaysa merkez sağında
        cb=xb0+s*lp/2; ct=np.polyval(f,yt)+s*lp*0.25; mode='1 cizgi'
    else: mode='serit yok'
    if lines:
        lat=(w/2-cb)/lp*LANE_M; head_rad=np.arctan2(ct-cb,yb-yt)   # PID için radyan; derece sadece ekran/CSV için
        info=dict(mode=mode,lat_m=round(float(lat),3),head_rad=round(float(head_rad),4),head_deg=round(float(np.degrees(head_rad)),1))
        cv2.line(out,(int(cb),yb),(int(ct),yt),(0,255,255),3)
    cv2.line(out,(w//2,yb),(w//2,yb-40),(255,255,255),2)
    t=mode+(f"  yanal {info['lat_m']:+.2f} m  aci {info['head_deg']:+.0f} deg" if info else "")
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
    """Kamera karesinden serit hatasini hesaplar.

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
    return float(info['lat_m']), float(info['head_rad']), cizgi
