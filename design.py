"""Every size, weight and motor limit of the robot (metres, kilograms, newton metres).
Robot frame: x forward, y left, z up."""
LINK = 0.22                 # thigh and shin are equally long
WHEEL_R, WHEEL_W = 0.10, 0.045
TRACK = 0.38                # between the two wheels
BODY = (0.30, 0.22, 0.16)   # length, width, height
BODY_UP = 0.03              # centre of the body above the hips
MASS = dict(body=9.0, thigh=0.9, shin=0.5, wheel=0.7)

HIP, KNEE, WHEEL = 45.0, 60.0, 12.0     # strongest pull of each motor
LEG_MIN, LEG_MAX, LEG = 0.15, 0.425, 0.31    # hip to axle: folded, stretched, normal
