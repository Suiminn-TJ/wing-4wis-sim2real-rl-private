"""Command-only pose smoothing must not grant extra visibility or move a gate."""
import math
from dataclasses import replace
import unittest
import numpy as np
from innovation import DT,DEG,XY_CAP,ANGLE_CAP,Correction,Packet,check,wrap

class CorrectionTests(unittest.TestCase):
    def packet(self,x=0.,y=0.,angle=0.,v=0.,w=0.,ok=True):
        return Packet(np.array((x,y,angle),float),np.array((v,0.,w),float),ok)

    def test_constant_translation_and_pure_spin(self):
        for v,w in ((.31,0.),(0.,.27)):
            unit=Correction("combined")
            start=math.pi-.01 if w else 0.
            for k in range(64):
                t=k*DT
                z=self.packet(t*v,0.,wrap(start+w*t),v,w)
                r=unit.command_pose(z,t,t-.06,0.)
                np.testing.assert_allclose(r.pose,z.pose,rtol=0,atol=1.e-12)
                self.assertIs(r.twist,z.twist)
                self.assertEqual(z.valid,r.valid)

    def test_caps_decay_and_independence(self):
        for mode in ("position","combined","bearing"):
            unit=Correction(mode)
            unit.command_pose(self.packet(),0.,-.06,0.)
            p=self.packet(.009,-.012,1.4*DEG)
            before=p.pose.copy()
            out=unit.command_pose(p,DT,DT-.06,0.)
            np.testing.assert_array_equal(p.pose,before)
            self.assertAlmostEqual(np.linalg.norm(out.pose[:2]-before[:2]),0 if mode=="bearing" else XY_CAP)
            self.assertAlmostEqual(before[2]-out.pose[2],0 if mode=="position" else ANGLE_CAP)
            for k in range(2,150):
                out=unit.command_pose(p,k*DT,k*DT-.06,0.)
            np.testing.assert_allclose(out.pose,p.pose,rtol=0,atol=1.e-7)

    def test_breaks_erase_old_correction(self):
        for t,stamp,ok in ((.04,-.17,True),(.04,-.06,True),(.06,0.,True),
                           (.04,.08,True),(.04,-.02,False)):
            unit=Correction("combined")
            unit.command_pose(self.packet(),0.,-.06,0.)
            prior=self.packet(.006,.003,.01)
            unit.command_pose(prior,.02,-.04,0.)
            p=replace(prior,valid=ok)
            out=unit.command_pose(p,t,stamp,0.)
            np.testing.assert_array_equal(out.pose,p.pose)
            self.assertEqual(out.valid,p.valid)
            self.assertEqual(unit.xy_residual,0j)
            self.assertEqual(unit.yaw_residual,0.)

    def test_jump_and_no_double_alignment(self):
        unit=Correction("combined")
        unit.command_pose(self.packet(),0.,-.06,0.)
        for i,p in enumerate((self.packet(.03),self.packet(.03,0.,-3.*DEG)),1):
            t=i*DT
            np.testing.assert_allclose(unit.command_pose(p,t,t-.06,0.).pose,p.pose,atol=1.e-12)
        with self.assertRaises(ValueError):unit.command_pose(p,3.*DT,0.,.001)

    def test_replay_needs_only_public_tuples(self):
        unit=Correction("combined")
        data=np.full((45,12),np.nan)
        out=[]
        for i,row in enumerate(data):
            z=self.packet(.0025*i+.001*(i%2),.0002,.02,.125)
            row[:2]=(i,i-3)
            row[5:8]=z.twist
            row[8]=1
            row[9:12]=z.pose
            out.append(unit.command_pose(z,i*DT,i*DT-.06,0.).pose)
        tape=dict(adjust_clock=np.array(unit.timeline),wall_log=data,control_pose=np.array(out))
        self.assertEqual(check(tape,"combined")["replayed"],len(data))
        tape["control_pose"][9,2]+=.01
        with self.assertRaises(AssertionError):check(tape,"combined")
