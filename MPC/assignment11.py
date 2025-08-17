import numpy as np
import sys
sys.path.insert(0, "C:\SDM\MPC")
from sim.sim1d import sim_run

# simulator options
options = {}
options["FIG_SIZE"] = [8,8]
options["FULL_RECALCULATE"] = True

class ModelPredictiveControl:
    def __init__(self):
        self.horizon = 20
        self.dt = 0.2
        
        #reference or set point the controller will achieve
        self.reference = [50,0,0]
        
    def plant_model(self, prev_state, dt, pedal, steering):
        x_t = prev_state[0]
        v_t = prev_state[3] #m/s
        
        # mapping pedal change to acceleration
        a_t = pedal
        
        x_t_1 = x_t + v_t*dt
        v_t_1 = v_t + a_t*dt - v_t/25.0
        
        return [x_t_1, 0, 0, v_t_1]
    
    def cost_function(self, u, *args):
        state = args[0]
        ref = args[1]
        cost = 0.0
        
        for k in range(0, self.horizon):
            v_start = state[3]
            state = self.plant_model(state, self.dt, u[k], u[k+1])
            
            # position cost:
            cost += abs(ref[0] - state[0])
            
            #speed limit cost:
            speed_kph = state[3]*3.6
            if(speed_kph > 10.0):
                cost += speed_kph*100
               
        
        return cost
    
sim_run(options, ModelPredictiveControl)
