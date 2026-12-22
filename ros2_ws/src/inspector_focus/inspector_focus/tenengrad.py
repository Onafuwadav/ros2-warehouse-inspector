# Tenengrad sharpness score for gray images, free of ROS so tests and eval scripts can reuse it

import cv2
import numpy as np

SOBEL_SIZES = (1, 3, 5, 7)


# BGR or gray uint8 image -> single channel float64 gray image
# Raises ValueError for any other shape
def to_gray(image: np.ndarray) -> np.ndarray:
    if image.ndim == 2:
        return image.astype(np.float64)
    if image.ndim == 3 and image.shape[2] == 3:
        return cv2.cvtColor(image, cv2.COLOR_BGR2GRAY).astype(np.float64)
    raise ValueError(f'expected HxW or HxWx3 image, got shape {image.shape}')


# image and ROI in pixels -> cropped view clipped to the image; width or height 0 means whole image
# Raises ValueError if a value is negative or the ROI lies completely outside the image
def crop_roi(image: np.ndarray, x: int, y: int, width: int, height: int) -> np.ndarray:
    if width == 0 or height == 0:
        return image
    if x < 0 or y < 0 or width < 0 or height < 0:
        raise ValueError('ROI values must be >= 0')
    crop = image[y:y + height, x:x + width]
    if crop.size == 0:
        raise ValueError(f'ROI ({x}, {y}, {width}, {height}) is outside image {image.shape}')
    return crop


# gray image -> mean squared Sobel gradient magnitude; bigger is sharper, 0 for an empty image
# Raises ValueError for a non 2-D image or a Sobel size OpenCV does not support
def tenengrad(gray: np.ndarray, ksize: int = 3) -> float:
    if gray.ndim != 2:
        raise ValueError(f'expected a 2-D grayscale image, got shape {gray.shape}')
    if ksize not in SOBEL_SIZES:
        raise ValueError(f'ksize must be one of {SOBEL_SIZES}, got {ksize}')
    if gray.size == 0:
        return 0.0
    gx = cv2.Sobel(gray, cv2.CV_64F, 1, 0, ksize=ksize)
    gy = cv2.Sobel(gray, cv2.CV_64F, 0, 1, ksize=ksize)
    return float(np.mean(gx * gx + gy * gy))
