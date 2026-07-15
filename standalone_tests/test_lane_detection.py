import cv2
import numpy as np
import os

print("Otoyol resmi olusturuluyor...")
img = np.zeros((480, 640, 3), dtype=np.uint8)
img[:] = (60, 60, 60) # Asfalt
# Cimenlik
cv2.rectangle(img, (0, 0), (150, 480), (30, 100, 30), -1)
cv2.rectangle(img, (490, 0), (640, 480), (30, 100, 30), -1)

# Sol serit (beyaz)
cv2.line(img, (200, 480), (280, 240), (255, 255, 255), 10)
# Sag serit (sari)
cv2.line(img, (440, 480), (360, 240), (0, 255, 255), 10)

print("Kus Bakisi (Bird's Eye View) donusumu uygulaniyor...")
src_points = np.float32([[280, 240], [360, 240], [200, 480], [440, 480]])
dst_points = np.float32([[100, 0], [540, 0], [100, 480], [540, 480]])
matrix = cv2.getPerspectiveTransform(src_points, dst_points)
birds_eye = cv2.warpPerspective(img, matrix, (640, 480))

# Renk Maskeleme
print("Sari ve beyaz renk filtreleri uygulaniyor...")
hsv = cv2.cvtColor(birds_eye, cv2.COLOR_BGR2HSV)
lower_white = np.array([0, 0, 200])
upper_white = np.array([180, 25, 255])
mask_white = cv2.inRange(hsv, lower_white, upper_white)

lower_yellow = np.array([20, 100, 100])
upper_yellow = np.array([30, 255, 255])
mask_yellow = cv2.inRange(hsv, lower_yellow, upper_yellow)

mask_combined = cv2.bitwise_or(mask_white, mask_yellow)
mask_colored = cv2.cvtColor(mask_combined, cv2.COLOR_GRAY2BGR)

# Ekrana yazdirmak icin gorselleri birlestir (2x2 grid)
row1 = cv2.hconcat([img, birds_eye])

output = birds_eye.copy()
# Beyaz (sol) seritler
contours_w, _ = cv2.findContours(mask_white, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
for cnt in contours_w:
    cv2.drawContours(output, [cnt], -1, (0, 0, 255), 3)

# Sari (sag) seritler
contours_y, _ = cv2.findContours(mask_yellow, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
for cnt in contours_y:
    cv2.drawContours(output, [cnt], -1, (255, 0, 0), 3)

# Merkez cizgisi
cv2.line(output, (320, 0), (320, 480), (0, 255, 0), 2)
cv2.putText(output, "MERKEZ (0 Hedef)", (330, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)

row2 = cv2.hconcat([mask_colored, output])
final_img = cv2.vconcat([row1, row2])

cv2.putText(final_img, "1. Kamera (Ham)", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1, (255,255,255), 2)
cv2.putText(final_img, "2. Kus Bakisi (Warp)", (650, 30), cv2.FONT_HERSHEY_SIMPLEX, 1, (255,255,255), 2)
cv2.putText(final_img, "3. Renk Maskesi (W+Y)", (10, 510), cv2.FONT_HERSHEY_SIMPLEX, 1, (255,255,255), 2)
cv2.putText(final_img, "4. Algilama ve Merkezleme", (650, 510), cv2.FONT_HERSHEY_SIMPLEX, 1, (255,255,255), 2)

artifact_dir = r"C:\Users\Otonom Araç\.gemini\antigravity-ide\brain\1a16d09a-1e99-460f-bec1-76ca00906161"
output_path = os.path.join(artifact_dir, "lane_detection_result.png")
is_success, im_buf_arr = cv2.imencode(".png", final_img)
im_buf_arr.tofile(output_path)
print(f"\nTEST BASARILI! Cikti kaydedildi: {output_path}")
