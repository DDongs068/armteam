"""
shared — Shared code package for Team 1 / Team 2 (do not edit)

Modules:
    contract      : experiment contract constants (grid, reach rule, seed, groups)
    interfaces    : Goal, IkResult, IkSolver (interface the teams implement)
    workspace     : goal grid, reach rule, success rate by distance
    dynamics      : URDF static gravity torque → max torque ratio
    moveit_client : MoveIt 2 service calls (IK / FK / collision check)
    mock_ik       : fake solver for pipeline checks without ROS (do not report)
    runner        : solves the whole grid and saves the results
    evaluate      : summary metrics + comparison of the two teams' results
"""
