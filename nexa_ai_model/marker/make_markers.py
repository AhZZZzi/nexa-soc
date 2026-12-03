#------------------------------------------------------------------------------
#  NEXA-SoC | UAV AI System-on-Chip
#------------------------------------------------------------------------------
#  File        : make_markers.py
#  Module      : make_markers
#  Description : Generates printable ArUco 4x4_50 markers (ID 0 and ID 1).
#  Version     : 1.1
#  Notes       : - Output: marker/output/*.png
#------------------------------------------------------------------------------
from pathlib import Path
import cv2

out = Path(__file__).resolve().parent / "output"
out.mkdir(exist_ok=True)
d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)

for mid, cm in ((0, 40), (1, 8)):
    img = cv2.aruco.generateImageMarker(d, mid, 600)           # black area: 600 px
    img = cv2.copyMakeBorder(img, 100, 100, 100, 100,          # one-cell white border
                             cv2.BORDER_CONSTANT, value=255)
    found = cv2.aruco.ArucoDetector(d).detectMarkers(img)[1]   # self-check
    assert found is not None and found.flatten().tolist() == [mid]
    path = out / f"marker_id{mid}_{cm}cm.png"
    cv2.imwrite(str(path), img)
    print(f"{path.name}: print so that the BLACK EDGE = {cm} cm")
