import numpy as np
import sys
sys.path.insert(0, "C:\SDM\MPC")
from sim.sim2d import sim_run

# Simulator options.
options = {}
options['FIG_SIZE'] = [8,8]
options['OBSTACLES'] = False

class ModelPredictiveControl:
    def __init__(self):
        self.horizon = 20
        self.dt = 0.2

        # Reference or set point the controller will achieve.
        self.reference1 = [10, 10, 0]
        self.reference2 = [10, 2, 3.14/2]

    def plant_model(self, prev_state, dt, pedal, steering):
        x_t = prev_state[0]
        y_t = prev_state[1]
        psi_t = prev_state[2]
        v_t = prev_state[3]
        
        beta = steering
        a_t = pedal
        
        v_t_1 = v_t + a_t*dt - v_t/25.0
        
        x_dot = v_t*np.cos(psi_t)
        y_dot = v_t*np.sin(psi_t)
        psi_dot = v_t*np.tan(beta)/2.5
        
        x_t += x_dot*dt
        y_t += y_dot*dt
        psi_t += psi_dot*dt
        
        return [x_t, y_t, psi_t, v_t_1]

    def cost_function(self,u, *args):
        state = args[0]
        ref = args[1]
        cost = 0.0
        
        for k in range(0, self.horizon):
            ts = [0,1]
            v_start = state[3]
            state = self.plant_model(state, self.dt, u[k], u[k+1])
            
            cost += abs(ref[0] - state[0]) # x
            cost += abs(ref[1] - state[1]) # y
            cost += abs(ref[2] - state[2]) # psi angle
            
        return cost

sim_run(options, ModelPredictiveControl)
