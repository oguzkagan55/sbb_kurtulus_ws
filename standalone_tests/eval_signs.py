import os
import cv2
import numpy as np
from ultralytics import YOLO

def main():
    model = YOLO("best.pt")
    folder = "tabela gorselerı ve adı"
    if not os.path.exists(folder):
        print(f"Folder not found: {folder}")
        return
        
    images = os.listdir(folder)
    
    print(f"Testing {len(images)} images in {folder}...")
    for img_name in images:
        if not img_name.lower().endswith((".png", ".jpg", ".jpeg")): continue
        img_path = os.path.join(folder, img_name)
        frame = cv2.imread(img_path)
        if frame is None: continue
        
        results = model(frame, conf=0.15, verbose=False)
        
        detected = []
        for result in results:
            for box in result.boxes:
                sinif_id = int(box.cls[0])
                original_label = model.names[sinif_id].upper()
                
                x1, y1, x2, y2 = map(int, box.xyxy[0])
                roi = frame[max(0, y1):y2, max(0, x1):x2]
                if roi.size == 0: continue
                
                hsv_roi = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
                mask_red = cv2.inRange(hsv_roi, np.array([0, 100, 100]), np.array([10, 255, 255]))
                mask_white = cv2.inRange(hsv_roi, np.array([0, 0, 150]), np.array([180, 50, 255]))
                red_ratio = cv2.countNonZero(mask_red) / (roi.shape[0] * roi.shape[1] + 1e-5)
                white_ratio = cv2.countNonZero(mask_white) / (roi.shape[0] * roi.shape[1] + 1e-5)
                
                M = cv2.moments(mask_white)
                is_left, is_right = False, False
                if M["m00"] > 50:
                    cX = int(M["m10"] / M["m00"])
                    width = roi.shape[1]
                    if cX < (width / 2) - 5: is_left = True
                    if cX > (width / 2) + 5: is_right = True
                    
                new_label = original_label
                if "SAG" in new_label or "SOL" in new_label:
                    if is_left and "SAG" in new_label: new_label = new_label.replace("SAG", "SOL")
                    elif is_right and "SOL" in new_label: new_label = new_label.replace("SOL", "SAG")
                
                if "DONULMEZ" in new_label:
                    if is_left: new_label = "SOLA DONULMEZ"
                    if is_right: new_label = "SAGA DONULMEZ"
                    
                if "PARK" in new_label:
                    if red_ratio > 0.05: new_label = "IKI YONLU YOL"
                    elif white_ratio > 0.15: new_label = "SERIT DUZENLEME"
                    
                detected.append(f"[{original_label}] -> [{new_label}] | Red: {red_ratio:.3f}, Wht: {white_ratio:.3f}, L:{is_left} R:{is_right}")
                
        print(f"File: {img_name}")
        if not detected:
            print("  NO DETECTION")
        for d in detected:
            print("  " + d)

if __name__ == '__main__':
    main()
