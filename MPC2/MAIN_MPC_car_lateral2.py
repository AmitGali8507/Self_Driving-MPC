import numpy as np
import matplotlib.pyplot as plt
import support_files_car as sfc
import matplotlib.gridspec as gridspec
import matplotlib.animation as animation

# create an object for the support functions
support = sfc.SupportFilesCar()
constants = support.constants

# load the constant values needed in the main file
Ts = constants["Ts"]
outputs = constants["outputs"] # psi and Y
hz = constants["hz"]
x_dot = constants["x_dot"]
time_length = constants["time_length"]

# generate the reference signals
t = np.arrange(0, time_length+Ts, Ts)
r = constants["r"]
f = constants["f"]

psi_ref, X_ref, Y_ref = support.trajectory_generator(t, r, f)
sim_length = len(t) # number of control loop iterations
refSignals = np.zeros(len(X_ref)*outputs)

# Build up the reference signal vector:
# refSignal = [psi_ref_0, Y_ref_0, psi_ref_1, Y_ref_1, psi_ref_2, Y_ref_2, ... etc.]
k = 0
for i in range(0, len(refSignals), outputs):
    refSignals[i] = psi_ref[k]
    refSignals[i+1] = Y_ref[k]
    k = k+1
    
# Load the initial states
# If you want to put numbers here, please make sure that they are float and not
# integers. It means that you should add a point there.
# Example: Please write 0. in stead of 0 (Please add the point to make it float)
y_dot = 0.
psi = 0.
psi_dot = 0.
Y = Y_ref[0]+10.

states = np.array([y_dot, psi, psi_dot, Y])
statesTotal = np.zeros((len(t), len(states)))
statesTotal[0][0:len(states)]  states
psi_opt_total = np.zeros((len(t), hz))
Y_opt_total = np.zeros((len(t), hz))

# Load the initial input
U1=0 # Input at t = -1 s (steering wheel angle in rad (delta))
UTotal=np.zeros(len(t)) # To keep track all your inputs over time
UTotal[0]=U1

    
