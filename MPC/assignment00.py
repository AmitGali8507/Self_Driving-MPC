import numpy as np
import matplotlib.pyplot as plt
from scipy.optimize import minimize

class ModelPredictiveControl:
    def __init__(self):
        self.horizon = 40
        
    
    def plant_model(self, u, prev_temp):
        knob_angle = u
        
        knob_temp = knob_angle * 0.5
        
        tau = 6
        dT = (knob_temp - prev_temp)/tau
        
        return prev_temp + dT
    
    def cost_function(self, u):
        cost = 0.0
        temp = 0.0
        
        for i in range(0, self.horizon):
            temp = self.plant_model(u[i], temp)
            ideal_temp = 20
            if(temp != ideal_temp):
                cost += abs(temp-ideal_temp)
            
            
        return cost
    
mpc = ModelPredictiveControl()

# set bounds
bounds = []
for i in range(mpc.horizon):
    bounds += [[0, 180]]
    
# inpus to be filled
u = np.ones(mpc.horizon)

# Non-linear optimization
u_solution = minimize(mpc.cost_function, 
                      x0 = u,
                      method = "SLSQP",
                     bounds = bounds,
                     tol = 1e-8)

# Calculate dara for Plot 1
knob_angle_list = []
water_temp_list = []
t_list = []
knob_angle = 80
water_temp = 0.0
for t in range(40):
    t_list += [t]
    knob_angle_list += [knob_angle]
    water_temp_list += [water_temp]
    water_temp = mpc.plant_model(knob_angle, water_temp)
    
# create plot 1 - constant input
# subplot 1
plt.figure(figsize=(8,8))
plt.subplot(211)
plt.title("Constant Input")
plt.ylabel("Kknob angle")
plt.plot(t_list, knob_angle_list, "k")
plt.ylim(0,180)

# subplot 2
plt.subplot(212)
plt.ylabel("Water Temp")
plt.plot(t_list, water_temp_list, "ro")
plt.ylim(0,50)
plt.show()

# create data for plot 2
knob_angle_list = []
water_temp_list = []
t_list = []
water_temp = 0.0
for t in range(40):
    t_list += [t]
    knob_angle = u_solution.x[t]
    knob_angle_list += [knob_angle]
    water_temp_list += [water_temp]
    water_temp = mpc.plant_model(knob_angle, water_temp)
    

# create plot 2 - mpc
# subplot 1
plt.figure(figsize=(8,8))
plt.subplot(211)
plt.title("MPC")
plt.ylabel("Kknob angle")
plt.plot(t_list, knob_angle_list, "k")
plt.ylim(0,180)

# subplot 2
plt.subplot(212)
plt.ylabel("Water Temp")
plt.plot(t_list, water_temp_list, "ro")
plt.ylim(0,50)
plt.show()
    

