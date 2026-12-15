import cv2
from PIL import Image

cam = Image.open("src/missile/screen.png").convert("L")
target = Image.open("src/missile/target.png").convert("L")

sm = cv2.matchTemplate(cam, target, cv2.TM_CCOEFF_NORMED)
pos = cv2.minMaxLoc(sm)
