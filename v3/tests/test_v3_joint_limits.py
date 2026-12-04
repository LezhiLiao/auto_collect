import unittest
import numpy as np
from autocollect.joint_limits import controller_bounds
class Limits(unittest.TestCase):
    def test_panda_reference_does_not_override_controller_joint6(self):
        c={'mode':'real','robot':{'initial_q':[0.,.6],'model_evidence':{'controller_joint_limits_verified':True},'controller_joint_limits':{'lower_rad':[-2.,.43982265],'upper_rad':[2.,4.],'source':'controller revision fixture'}}}
        lo,hi=controller_bounds(c,[-3.,-.0175],[3.,3.75]);self.assertAlmostEqual(lo[1],.45982265);self.assertAlmostEqual(hi[1],3.75)
        c['robot']['initial_q'][1]=.29
        with self.assertRaisesRegex(ValueError,'initial_q'):controller_bounds(c,[-3.,-.0175],[3.,3.75])
    def test_missing_or_malformed_controller_evidence_rejected(self):
        c={'mode':'real','robot':{'initial_q':[0.]}}
        with self.assertRaises(ValueError):controller_bounds(c,[-3.],[3.])
        c['robot'].update(model_evidence={'controller_joint_limits_verified':True},controller_joint_limits={'lower_rad':[float('nan')],'upper_rad':[3.],'source':'fixture'})
        with self.assertRaises(ValueError):controller_bounds(c,[-3.],[3.])
