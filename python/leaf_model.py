"""Plant disease CNN (two TFLite models, cascade) for the UNO Q app."""
import base64
import io
import os

import numpy as np
from PIL import Image

try:
    from ai_edge_litert.interpreter import Interpreter
except ImportError:
    from tflite_runtime.interpreter import Interpreter

MODEL_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "models")
IMG_SIZE = 256
THRESHOLD = 0.97          # below this, model 2 is also tried
MIN_CONF = 60.0           # % ; below this -> "Unsure", no spray
SPRAY_MS_DISEASED = 2500  # pump time for a diseased leaf (ms)

CLASSES1 = [
    'Corn__common_rust', 'Corn__gray_leaf_spot', 'Corn__healthy',
    'Corn__northern_leaf_blight', 'Mango__diseased', 'Mango__healthy',
    'Sugarcane__bacterial_blight', 'Sugarcane__healthy', 'Sugarcane__red_rot',
    'Sugarcane__red_stripe', 'Sugarcane__rust', 'Wheat__brown_rust',
    'Wheat__healthy', 'Wheat__septoria', 'Wheat__yellow_rust',
]
CLASSES2 = [
    'Pepper__bell___bacterial_spot', 'Pepper__bell___healthy',
    'Potato___Early_blight', 'Potato___Late_blight', 'Potato___healthy',
    'Tomato_Bacterial_spot', 'Tomato_Early_blight', 'Tomato_Late_blight',
    'Tomato_Leaf_Mold', 'Tomato_Septoria_leaf_spot',
    'Tomato_Spider_mites_Two_spotted_spider_mite', 'Tomato__Target_Spot',
    'Tomato__Tomato_YellowLeaf__Curl_Virus', 'Tomato__Tomato_mosaic_virus',
    'Tomato_healthy',
]


class _Net:
    def __init__(self, filename):
        self.it = Interpreter(model_path=os.path.join(MODEL_DIR, filename), num_threads=4)
        self.it.allocate_tensors()
        self.inp = self.it.get_input_details()[0]
        self.out = self.it.get_output_details()[0]

    def __call__(self, img):  # img: HxWx3 uint8
        x = np.expand_dims(img, 0).astype(self.inp["dtype"])
        self.it.set_tensor(self.inp["index"], x)
        self.it.invoke()
        p = self.it.get_tensor(self.out["index"])[0].astype(np.float32)
        if not np.isclose(p.sum(), 1.0, atol=1e-2):  # logits -> softmax
            e = np.exp(p - p.max())
            p = e / e.sum()
        return p


_m1 = None
_m2 = None


def _models():
    """Load both TFLite models on first use (not at import time)."""
    global _m1, _m2
    if _m1 is None:
        _m1 = _Net("50_40.tflite")
        _m2 = _Net("50_20.tflite")
    return _m1, _m2


def _pretty(name):
    return name.replace("___", " ").replace("__", " ").replace("_", " ").strip()


def _to_array(image_b64):
    if image_b64.startswith("data:"):
        image_b64 = image_b64.split(",", 1)[1]
    im = Image.open(io.BytesIO(base64.b64decode(image_b64))).convert("RGB")
    return np.array(im.resize((IMG_SIZE, IMG_SIZE)))


def classify(image_b64):
    """Returns the dict the web UI expects for the 'cnn_result' message."""
    img = _to_array(image_b64)
    m1, m2 = _models()

    p1 = m1(img)
    i = int(p1.argmax())
    conf, name, model = float(p1[i]), CLASSES1[i], "model1"

    if conf < THRESHOLD:
        p2 = m2(img)
        j = int(p2.argmax())
        if float(p2[j]) > conf:
            conf, name, model = float(p2[j]), CLASSES2[j], "model2"

    conf_pct = round(conf * 100, 1)
    if conf_pct < MIN_CONF:
        return {"sample": None, "title": "Unsure - rescan", "conf": conf_pct,
                "probs": {"eb": 0, "lb": 0, "pm": 0, "hl": 0}, "sprayMs": 0,
                "model": model}

    healthy = name.lower().endswith("healthy")
    return {
        "sample": None,
        "title": _pretty(name),
        "conf": conf_pct,
        "probs": {"eb": 0, "lb": 0, "pm": 0, "hl": 0},
        "sprayMs": 0 if healthy else SPRAY_MS_DISEASED,
        "model": model,
    }