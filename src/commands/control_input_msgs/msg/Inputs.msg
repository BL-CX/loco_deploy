# State request and normalized motion inputs.
# command: 0 = none, 1 = passive, 2 = get up, 3 = get down, 4 = free stand, 5-9 = RL0-RL4.
# lx: left/right; ly: forward/back; rx: yaw; ry: other. Values are in [-1, 1].

int32 command

float32 lx
float32 ly
float32 rx
float32 ry
