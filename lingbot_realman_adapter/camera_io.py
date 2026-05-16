import urllib.request

import cv2
import numpy as np


def fetch_rgb_image(url: str):
    with urllib.request.urlopen(url) as response:
        raw = response.read()
    image = cv2.imdecode(np.frombuffer(raw, dtype=np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        raise RuntimeError(f"Failed to decode image from {url}")
    return image


def safe_fetch_rgb_image(url: str):
    try:
        return fetch_rgb_image(url)
    except Exception:
        return None
