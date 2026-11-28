import numpy as np
import matplotlib.pyplot as plt
from scipy.integrate import solve_ivp

state = np.array([1,2])#zeros(2)
def dot_state(t, state):
    x,y = state
    dot_state = np.array([-x+x*y, y-x*y])
    return dot_state 

sol = solve_ivp(dot_state, [0, 200], state, t_eval=np.linspace(0, 20, 30000))
print(sol.y[0])
plt.plot(sol.y[0], sol.y[1], label='y vs x')
plt.xlabel('x')
plt.ylabel('y')
plt.legend()
plt.grid()
plt.show()