#!/usr/bin/env python3
"""
AutoTrack AI - Levha / isik / yaya taniyici (WP3: FR-10, FR-11, FR-12, FR-14)
Sorumlu: Meryem Betul Abdulrahman

detector_node.py bu dosyadaki iki fonksiyonu cagirir:
    load_model(model_yolu)   -> dugum acilirken bir kez
    detect(model, goruntu)   -> her karede; [(sinif_adi, skor, cx, cy, w, h), ...] dondurur

Jetson'da PyTorch yok. Model TensorRT motoru (.engine) olarak calisir (NFR-01, NFR-03):
    best.pt --(laptop)--> best_896x512.onnx --(Jetson, trtexec --fp16)--> best.engine
Model 896x512 girisle disa aktarildi: ZED goruntusu kucultulmeden girer, kucuk levhalar
daha uzaktan gorulur (16 Kasim olcumu: 640 giriste dur levhasi ~70 px'ten, 896'da ~45 px'ten).
On islem girisi motorun kendi boyutundan okur; 640x640 motorla da calisir.
Ayni dosya laptopta .onnx ile de calisir (onnxruntime); test icin.

Kutular GELEN GORUNTUNUN pikseli cinsindendir (ZED su an 896x512 yayinliyor).
"""

import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "common"))

NMS_IOU = 0.45          # ayni nesneye cizilen ust uste kutulari birlestirme esigi
DEFAULT_MIN_SCORE = 0.70
DEFAULT_CONFIRM_FRAMES = 3   # FR-14: bir sinif ancak N kare ust uste gorulunce yayinlanir
DEFAULT_MAX_BOX_AREA = 0.60  # alani goruntunun %60'indan buyuk kutu atilir (pistte levha bu kadar buyuk olmaz)


# ----------------------------------------------------------------------------
# Motorlar: ikisi de infer(blob) -> (1, 4+sinif, N) numpy dizisi dondurur
# ----------------------------------------------------------------------------
class _TensorRTBackend:
    """Jetson: TensorRT 8.4 + pycuda."""

    def __init__(self, path):
        import tensorrt as trt
        import pycuda.driver as cuda
        import pycuda.autoinit  # noqa: F401  (CUDA baglamini acar)

        self.cuda = cuda
        logger = trt.Logger(trt.Logger.WARNING)
        with open(path, "rb") as f, trt.Runtime(logger) as runtime:
            self.engine = runtime.deserialize_cuda_engine(f.read())
        if self.engine is None:
            raise RuntimeError("TensorRT motoru acilamadi: %s (bu Jetson'da mi uretildi?)" % path)
        self.context = self.engine.create_execution_context()
        self.stream = cuda.Stream()

        self.bindings, self.inputs, self.outputs = [], [], []
        for i in range(self.engine.num_bindings):
            shape = tuple(self.engine.get_binding_shape(i))
            dtype = trt.nptype(self.engine.get_binding_dtype(i))
            host = cuda.pagelocked_empty(int(np.prod(shape)), dtype)
            dev = cuda.mem_alloc(host.nbytes)
            self.bindings.append(int(dev))
            item = {"host": host, "dev": dev, "shape": shape}
            (self.inputs if self.engine.binding_is_input(i) else self.outputs).append(item)
        self.input_hw = self.inputs[0]["shape"][2:4]

    def infer(self, blob):
        inp, out = self.inputs[0], self.outputs[0]
        np.copyto(inp["host"], blob.ravel())
        self.cuda.memcpy_htod_async(inp["dev"], inp["host"], self.stream)
        self.context.execute_async_v2(self.bindings, self.stream.handle)
        self.cuda.memcpy_dtoh_async(out["host"], out["dev"], self.stream)
        self.stream.synchronize()
        return out["host"].reshape(out["shape"])


class _OnnxBackend:
    """Laptop: onnxruntime (test icin)."""

    def __init__(self, path):
        import onnxruntime as ort
        self.sess = ort.InferenceSession(path, providers=["CPUExecutionProvider"])
        self.name = self.sess.get_inputs()[0].name
        self.input_hw = tuple(self.sess.get_inputs()[0].shape[2:4])

    def infer(self, blob):
        return self.sess.run(None, {self.name: blob})[0]


# ----------------------------------------------------------------------------
# On ve son islem
# ----------------------------------------------------------------------------
def letterbox(img, new_hw):
    """Oran bozulmadan kucult, kalan yeri griyle doldur. (blob, olcek, sol_bosluk, ust_bosluk)"""
    h, w = img.shape[:2]
    nh, nw = new_hw
    r = min(nh / h, nw / w)
    rh, rw = int(round(h * r)), int(round(w * r))
    top, left = (nh - rh) // 2, (nw - rw) // 2
    canvas = np.full((nh, nw, 3), 114, dtype=np.uint8)
    canvas[top:top + rh, left:left + rw] = cv2.resize(img, (rw, rh), interpolation=cv2.INTER_LINEAR)
    blob = canvas[:, :, ::-1].transpose(2, 0, 1)[None]            # BGR->RGB, HWC->NCHW
    return np.ascontiguousarray(blob, dtype=np.float32) / 255.0, r, left, top


def _nms(boxes, scores, iou_thr):
    """boxes: (N,4) x1,y1,x2,y2. Tutulacak kutularin sirasini dondurur."""
    x1, y1, x2, y2 = boxes.T
    areas = (x2 - x1) * (y2 - y1)
    order = scores.argsort()[::-1]
    keep = []
    while order.size:
        i = order[0]
        keep.append(i)
        xx1 = np.maximum(x1[i], x1[order[1:]])
        yy1 = np.maximum(y1[i], y1[order[1:]])
        xx2 = np.minimum(x2[i], x2[order[1:]])
        yy2 = np.minimum(y2[i], y2[order[1:]])
        inter = np.clip(xx2 - xx1, 0, None) * np.clip(yy2 - yy1, 0, None)
        iou = inter / (areas[i] + areas[order[1:]] - inter + 1e-9)
        order = order[1:][iou <= iou_thr]
    return keep


def postprocess(output, r, left, top, img_hw, class_names, min_score, max_box_area=1.0):
    """YOLOv8 ciktisi (1, 4+sinif, N) -> [(sinif_adi, skor, cx, cy, w, h)], goruntu pikseli."""
    pred = output[0].T                                  # (N, 4+sinif): cx, cy, w, h, sinif skorlari
    cls_scores = pred[:, 4:]
    cls_ids = cls_scores.argmax(1)
    scores = cls_scores[np.arange(len(pred)), cls_ids]
    m = scores >= min_score
    if not m.any():
        return []
    pred, cls_ids, scores = pred[m], cls_ids[m], scores[m]

    cx = (pred[:, 0] - left) / r
    cy = (pred[:, 1] - top) / r
    w, h = pred[:, 2] / r, pred[:, 3] / r
    x1, y1 = np.clip(cx - w / 2, 0, img_hw[1]), np.clip(cy - h / 2, 0, img_hw[0])
    x2, y2 = np.clip(cx + w / 2, 0, img_hw[1]), np.clip(cy + h / 2, 0, img_hw[0])
    boxes = np.stack([x1, y1, x2, y2], 1)

    # NMS sinif bazinda: farkli siniflarin kutulari birbirini silmesin
    offset = cls_ids[:, None] * (max(img_hw) + 1.0)
    keep = _nms(boxes + offset, scores, NMS_IOU)
    out = []
    for i in keep:
        bx1, by1, bx2, by2 = boxes[i]
        # Ekranin cogunu kaplayan kutu: pistte hicbir levha/isik bu kadar buyuk gorunmez.
        # Model karincali/bulanik goruntude ekranin ~%70'ine "sign_speed_limit" diyebiliyor.
        # Alan esigi %60: kameraya cok yakin bir yaya bile (boyu ekran kadar, eni dar) ~%35'i gecmez.
        if (bx2 - bx1) * (by2 - by1) >= max_box_area * img_hw[0] * img_hw[1]:
            continue
        out.append((class_names[int(cls_ids[i])], float(scores[i]),
                    float((bx1 + bx2) / 2), float((by1 + by2) / 2),
                    float(bx2 - bx1), float(by2 - by1)))
    return out


class TemporalFilter:
    """FR-14: bir sinif ancak N kare UST USTE gorulunce gecer. Tek karelik yanlis
    tespitler araci durdurmasin diye. N=3, 15 FPS'te ~0,2 sn gecikme demek."""

    def __init__(self, n_frames, per_class=None):
        self.n = max(1, int(n_frames))
        # Sinifa ozel N (ornek: isiklar 5). Verilmeyen sinif genel N'i kullanir.
        self.per_class = {c: max(1, int(v)) for c, v in (per_class or {}).items()}
        self.streak = {}

    def needed(self, cls):
        return self.per_class.get(cls, self.n)

    def update(self, dets):
        seen = {d[0] for d in dets}
        self.streak = {c: self.streak.get(c, 0) + 1 for c in seen}
        return [d for d in dets if self.streak[d[0]] >= self.needed(d[0])]


def apply_class_scores(dets, min_score, class_min_score):
    """Sinifa ozel esik: isik siniflari icin daha yuksek esik (19 Kasim'da isik yokken
    light_yellow 0.71-0.75 ve light_red 0.80 yanlis tespitleri). Verilmeyen sinif genel esigi kullanir."""
    if not class_min_score:
        return dets
    return [d for d in dets if d[1] >= class_min_score.get(d[0], min_score)]


# ----------------------------------------------------------------------------
# detector_node.py'nin cagirdigi iki fonksiyon
# ----------------------------------------------------------------------------
class Detector:
    def __init__(self, backend, class_names, min_score, confirm_frames,
                 max_box_area=DEFAULT_MAX_BOX_AREA, class_min_score=None,
                 class_confirm_frames=None):
        self.backend = backend
        self.class_names = class_names
        self.min_score = min_score
        self.max_box_area = max_box_area
        self.class_min_score = {c: float(v) for c, v in (class_min_score or {}).items()}
        # Model ciktisi en dusuk esikle suzulur, sinifa ozel esik sonra uygulanir
        self.base_score = min([min_score] + list(self.class_min_score.values()))
        self.filter = TemporalFilter(confirm_frames, class_confirm_frames)

    def raw_detect(self, image):
        blob, r, left, top = letterbox(image, self.backend.input_hw)
        output = self.backend.infer(blob)
        n_cls = output.shape[1] - 4
        if n_cls != len(self.class_names):
            raise RuntimeError("Model %d sinif veriyor ama configs/classes.txt'de %d ad var"
                               % (n_cls, len(self.class_names)))
        dets = postprocess(output, r, left, top, image.shape[:2], self.class_names,
                           self.base_score, self.max_box_area)
        return apply_class_scores(dets, self.min_score, self.class_min_score)

    def detect(self, image):
        return self.filter.update(self.raw_detect(image))


def load_model(model_path, class_names=None, min_score=None, confirm_frames=None,
               max_box_area=None, class_min_score=None, class_confirm_frames=None):
    """Model dosyasi yoksa None dondurur: dugum acilir, uyari verir, tespit yayinlamaz."""
    if None in (class_names, min_score, confirm_frames, max_box_area, class_min_score,
                class_confirm_frames):
        from autotrack_config import load_config, project_path
        from perception_helpers import read_class_names
        cfg = load_config().get("detector", {})
        if class_min_score is None:
            class_min_score = cfg.get("class_min_score") or {}
        if class_confirm_frames is None:
            class_confirm_frames = cfg.get("class_confirm_frames") or {}
        if class_names is None:
            # Sira egitimdeki sirayla ayni olmali (Roboflow: alfabetik). Bkz. configs/data.yaml
            class_names = read_class_names(project_path("configs/classes.txt"))
        if min_score is None:
            min_score = float(cfg.get("min_score", DEFAULT_MIN_SCORE))
        if confirm_frames is None:
            confirm_frames = int(cfg.get("confirm_frames", DEFAULT_CONFIRM_FRAMES))
        if max_box_area is None:
            max_box_area = float(cfg.get("max_box_area", DEFAULT_MAX_BOX_AREA))

    if not os.path.isfile(model_path):
        print("[detector] UYARI: model dosyasi yok: %s  -> tespit yapilmayacak" % model_path)
        return None
    if model_path.endswith(".onnx"):
        backend = _OnnxBackend(model_path)
    else:
        backend = _TensorRTBackend(model_path)
    print("[detector] model yuklendi: %s  giris %sx%s  esik %.2f  N=%d"
          % (model_path, backend.input_hw[1], backend.input_hw[0], min_score, confirm_frames))
    if class_min_score or class_confirm_frames:
        print("[detector] sinifa ozel esik %s  N %s" % (class_min_score, class_confirm_frames))
    return Detector(backend, class_names, min_score, confirm_frames, max_box_area,
                    class_min_score, class_confirm_frames)


def detect(model, image):
    if model is None:
        return None          # detector_node "henuz baglanmadi" uyarisi verir, yayin yapmaz
    return model.detect(image)


# ----------------------------------------------------------------------------
# ROS'suz deneme ve hiz olcumu:
#   python3 src/perception/detector.py models/best.engine [resim.jpg]
# ----------------------------------------------------------------------------
if __name__ == "__main__":
    import time
    path = sys.argv[1] if len(sys.argv) > 1 else "models/best.engine"
    det = load_model(path)
    if det is None:
        sys.exit(1)
    img = cv2.imread(sys.argv[2]) if len(sys.argv) > 2 else None
    if img is None:
        img = np.random.randint(0, 255, (512, 896, 3), dtype=np.uint8)
        print("Resim verilmedi: 896x512 rastgele goruntuyle sadece hiz olculuyor.")
    for _ in range(10):                       # isinma turlari olcume katilmaz
        det.raw_detect(img)
    n, t0 = 100, time.time()
    for _ in range(n):
        dets = det.raw_detect(img)
    dt = (time.time() - t0) / n
    print("Kare basina %.1f ms  ->  %.1f FPS (on islem + model + son islem)" % (dt * 1000, 1 / dt))
    for d in dets:
        print("  %-26s skor %.2f  merkez (%.0f, %.0f)  boyut %.0fx%.0f" % d)
