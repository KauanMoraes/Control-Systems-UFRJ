import matplotlib.pyplot as plt
import numpy as np

def simulate_y_y_doy(t_range, y, y_dot):
    t = np.linspace(t_range[0], t_range[1], len(y))
    plt.plot(y, y_dot)
    plt.xlabel('y')
    plt.ylabel('y_dot')
    plt.legend()
    plt.show()

def derive_y_dot(y, t):
    y_dot = np.gradient(y, t)
    return y_dot


y= np.linspace(-2,2,1000)
for k in range(1, 6):
    w =  np.sqrt(2 *(1/2**k+y**4/4-y**2/2))
    plt.plot(y, w, label = f'k={1/2**k}')
    plt.plot(y, -w, label = f'k={-1/2**k}')
w =  np.sqrt(2 *(-2+y**4/4-y**2/2))
plt.plot(y, w, label = f'C=-2+')
plt.plot(y, -w, label = f'C=-2-')
plt.xlabel('y')
plt.ylabel('w')
plt.legend()
plt.show()
