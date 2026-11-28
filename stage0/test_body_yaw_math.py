import unittest
from body_yaw_math import project_yaw,validate_rotation
R=[0.,1.,0.,-1.,0.,0.,0.,0.,1.]
C=[.1,0.,0.,0.,.2,0.,0.,0.,.3]


class BodyTests(unittest.TestCase):
    def test_yaw_sign_and_variance_preserved(self):
        z,c=project_yaw([100.,-200.,-.5],C,R,1e6)
        self.assertEqual(z,-.5);self.assertEqual(c[8],.3);self.assertEqual(c[0],1e6)
    def test_covariance_uses_rotation_not_raw_index(self):
        r=[0.,0.,1.,0.,1.,0.,-1.,0.,0.]
        z,c=project_yaw([.5,.6,.7],C,r,1e6)
        self.assertEqual(z,-.5);self.assertEqual(c[8],.1)
    def test_invalid_or_unknown_covariance_rejected(self):
        for c in [[0.]*9,[-1.]+[0.]*8,[1e-9,0,0,0,1e-9,0,0,0,1e-9]]:
            with self.assertRaises(ValueError):project_yaw([0,0,1],c,R,1e6)
    def test_reflection_not_allowed(self):
        with self.assertRaises(ValueError):validate_rotation([1,0,0,0,1,0,0,0,-1])
    def test_nonfinite_not_allowed(self):
        with self.assertRaises(ValueError):project_yaw([0,0,float('nan')],C,R,1e6)


if __name__=='__main__':unittest.main()
