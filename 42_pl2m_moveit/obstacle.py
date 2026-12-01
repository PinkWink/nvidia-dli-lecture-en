"""Lesson 42: position and size of the obstacle. The simulator (pl2m_moveit.py) and the MoveIt side (add_obstacle.py) use the same values.

The robot stands at the origin facing +x. The post and cup sit on the path the fingertip takes when the left arm goes from home to ready.
Coordinates are relative to where the robot started (odom), in m.
"""
POST_XY = (0.38, 0.15)                 # position of the post
POST_SIZE = (0.03, 0.03, 0.47)         # size of the post (0.47 m tall from the ground)
CUP_RADIUS, CUP_HEIGHT, CUP_MASS = 0.03, 0.09, 0.2     # cup placed on top of the post [m, m, kg]
CUP_CENTER = (POST_XY[0], POST_XY[1], POST_SIZE[2] + CUP_HEIGHT / 2)
# Box reported to MoveIt: encloses the post and cup together. 1 cm wider than the cup on each side, 2 cm taller
BOX_SIZE = (0.08, 0.08, POST_SIZE[2] + CUP_HEIGHT + 0.02)
BOX_CENTER = (POST_XY[0], POST_XY[1], BOX_SIZE[2] / 2)
