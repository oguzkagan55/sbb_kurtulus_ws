import numpy as np
import matplotlib.pyplot as plt
import math
import os

print("Pure Pursuit algoritmasi baslatiliyor...")

L = 2.7
Ld = 5.0
dt = 0.1
v = 2.0

state = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}

cx = np.arange(0, 50, 0.5)
cy = [math.sin(ix / 5.0) * 5.0 for ix in cx]

def get_target_point(state, cx, cy):
    dx = [state['x'] - ix for ix in cx]
    dy = [state['y'] - iy for iy in cy]
    d = np.hypot(dx, dy)
    target_idx = np.argmin(d)
    
    L_curr = 0.0
    while L_curr < Ld and target_idx < len(cx)-1:
        target_idx += 1
        dx_next = cx[target_idx] - cx[target_idx-1]
        dy_next = cy[target_idx] - cy[target_idx-1]
        L_curr += math.hypot(dx_next, dy_next)
    return cx[target_idx], cy[target_idx]

def pure_pursuit_control(state, tx, ty):
    alpha = math.atan2(ty - state['y'], tx - state['x']) - state['yaw']
    delta = math.atan2(2.0 * L * math.sin(alpha), Ld)
    return delta

x_history = []
y_history = []

plt.figure(figsize=(10, 6))
plt.ion() # Interaktif cizim modu aktif (Animasyon icin)

for i in range(400):
    tx, ty = get_target_point(state, cx, cy)
    delta = pure_pursuit_control(state, tx, ty)
    
    state['x'] += v * math.cos(state['yaw']) * dt
    state['y'] += v * math.sin(state['yaw']) * dt
    state['yaw'] += v / L * math.tan(delta) * dt
    
    x_history.append(state['x'])
    y_history.append(state['y'])
    
    # Ekrani guncelle (Animasyon)
    if i % 3 == 0: # Her 3 adimda bir ciz
        plt.clf()
        plt.plot(cx, cy, "-r", label="Hedef Yol (Referans)", linewidth=3)
        plt.plot(x_history, y_history, "-b", label="Gidilen Yörünge", linewidth=2)
        plt.plot(state['x'], state['y'], 'go', markersize=10, label="Arac")
        plt.plot(tx, ty, 'yx', markersize=10, label="Hedef Nokta (Lookahead)")
        plt.title(f"Yanal Kontrol (Pure Pursuit) Animasyonu - Adim: {i}")
        plt.xlabel("X Koordinati (m)")
        plt.ylabel("Y Koordinati (m)")
        plt.grid(True)
        plt.legend(loc="upper left")
        plt.pause(0.01)
        
    if state['x'] >= cx[-1]:
        break

plt.ioff()
print("\nTEST BASARILI! Animasyon tamamlandi. Pencereyi kapatabilirsiniz.")
plt.show()
