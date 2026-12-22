"""Pure numeric characterization of existing public FK/IK; no simulation."""
import math
import numpy as np
import pytest
from thesis.kinematics.ur5e_kinematics import forward_kinematics_tcp
from thesis.kinematics.ur5e_analytic_ik import solve_tcp_ik, equivalent_joint_values

@pytest.mark.parametrize("joints", [
 [0.0,-1.57,1.57,-1.57,-1.57,0.0],
 [0.07410470503122926,-2.0001941312855256,2.7498806245305594,-2.32047641020161,-1.5706066231436489,-1.496729150633021],
 [0.991003497147335,-1.3484153489326143,1.635612315855549,-1.8579966676671273,-1.5707956670848378,-0.5797930648307653]])
def test_known_reference_fk_ik_roundtrip(joints):
 target=forward_kinematics_tcp(joints)
 solutions=solve_tcp_ik(target,q6_des=joints[5])
 assert solutions
 # Numeric characterization tolerance only; evaluator gates are unchanged.
 assert any(np.allclose(forward_kinematics_tcp(q),target,rtol=0.0,atol=1e-8) for q in solutions)

def test_equivalent_representations_obey_exact_inclusive_limits():
 values=equivalent_joint_values(0.0,-2*math.pi,2*math.pi)
 assert values==[-2*math.pi,0.0,2*math.pi]
 assert all(-2*math.pi<=q<=2*math.pi for q in values)
