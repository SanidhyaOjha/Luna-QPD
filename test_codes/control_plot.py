import numpy as np
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec

freq = 1.0
hip_amp = 0.6
knee_amp = 0.8
hip_base = 0.0
knee_base = 0.8
phase = 0.0
window = 2.0  # seconds — change to 5.0 if needed

t = np.linspace(0, window, 1000)
angle = 2 * np.pi * freq * t + phase

hip_angle   = hip_base  + hip_amp  * np.sin(angle)
knee_angle  = knee_base + knee_amp * np.sin(angle)
knee_offset = knee_angle - np.pi / 4

fig, ax = plt.subplots(figsize=(10, 4))

ax.plot(t, hip_angle,   label='hip_angle',        color='#5b9bd5', linewidth=2)
ax.plot(t, knee_offset, label='knee_angle − π/4', color='#e07b54', linewidth=2, linestyle='--')

ax.axhline(0,          color='gray',  linewidth=0.8, linestyle=':',  label='zero')
ax.axhline( np.pi / 4, color='green', linewidth=0.8, linestyle='-.', label='±π/4')
ax.axhline(-np.pi / 4, color='green', linewidth=0.8, linestyle='-.')

ax.set_xlabel('time (s)')
ax.set_ylabel('angle (rad)')
ax.set_title(f'leg_gait  |  phase={phase:.2f} rad  |  window={window}s')
ax.legend(loc='upper right')
ax.grid(True, alpha=0.2)
ax.set_xlim(0, window)

plt.tight_layout()
plt.show()