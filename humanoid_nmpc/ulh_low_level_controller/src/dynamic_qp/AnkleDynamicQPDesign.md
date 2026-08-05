# Description:
This dynamic QP basically is a centroidal version of WBC.
    It seperates the centroidal dynamics of G1 from the whole Ultra-Light Humanoid.
    Set the contact midpoints between the G1 foot and 2WD2WS supporting face as point R and point L.
From that point, each 2WD2WS unit can be loaded with M_roll(1), F_load(3D).

# Decision Variable:
$$
[F_L \; M_{Lroll} \; F_R \; M_{Rroll}]
$$
# Input 
$$
v_{desiredG1Base}
$$

# Params
- Zero Roll Tracking: $k_p$, $k_d$
- Base Velocity Tracking: $k_v$
# Tracking Cost
$$
m_{G1}g + F_L + F_R = m_{G1}k_v(v_{desired}-v_{meased})
$$

$$
M=I_{wheelRoll}\{k_p(0-\theta_{roll}) \; + \;
k_v(0-\dot{\theta_{roll}})  
\} \; + \;
r \times F_{load}
$$

For each unit the equation 2 applies, the r is from wheel contact point to middle applied force point, loaded F is opposite sign of F_L and F_R

# Equality Constrain
$$
M_{L} + M_{R} = 0
$$

$$
arctan(\frac{\sqrt{F_x^2+F_y^2}}{F_z}) \le \mu
$$

$$
M_L, M_R \le M_{max}
$$

# Output:
$$
F_L \; F_R \; M_L \; M_R
$$
The torque of roll will directly goes to ankle roll joint controller, F_L, F_R are only publihsed for monitor.

# Implementation Details:
Pay attention turn off the low level PD controller for ankle roll joints,they are taken 
by this dynamics QP now.

All value params should be imported from yaml.

I_roll_wheel should be update from real-time pinnocchio of 2WD2WS unit.

The QP solver and pinnocchio should run on seperate threads
