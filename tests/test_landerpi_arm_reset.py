import sqlite3
import tempfile
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from test_landerpi_motion_guard import load_worker

m = load_worker()
FACTORY = [500,730,130,100,500,150]


class ArmReset(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup)
        root=Path(self.tmp.name)
        with sqlite3.connect(root/'init.d6a') as db:
            db.execute('CREATE TABLE ActionGroup (id,time,s1,s2,s3,s4,s5,s10)')
            db.execute('INSERT INTO ActionGroup VALUES (1,1500,500,730,130,100,500,150)')
        for name,value in [('GROUPS',root),('HOLD',root/'hold'),('CLOCK',lambda:0.),
                           ('ServosPosition',SimpleNamespace),('ServoPosition',SimpleNamespace)]:
            patcher=patch.object(m,name,value);patcher.start();self.addCleanup(patcher.stop)
        self.rig=Mock()
        self.rig.servos.get_subscription_count.return_value=1
        self.rig.drive.get_subscription_count.return_value=1
        self.rig.arm=lambda *a,**kw:m.Robot.arm(self.rig,*a,**kw)
        self.rig.reset_arm=lambda *a,**kw:m.Robot.reset_arm(self.rig,*a,**kw)
        self.rig.confirmed_pose.side_effect=lambda expected,*_:list(expected)

    def test_empty_reset_commands_factory_pose_and_verifies(self):
        result=self.rig.reset_arm(None,20)
        sent=self.rig.servos.publish.call_args.args[0].position
        self.assertEqual([p.id for p in sent],[1,2,3,4,5])
        self.assertEqual([p.position for p in sent],FACTORY[:5])
        self.assertTrue(result['arm_pose_verified']);self.assertTrue(result['gripper_preserved'])
        self.rig.pulse.assert_not_called();self.rig.drive.publish.assert_not_called()

    def test_held_object_is_not_released_or_forgotten(self):
        m.HOLD.touch();result=self.rig.reset_arm(None,20)
        self.assertEqual([p.id for p in self.rig.servos.publish.call_args.args[0].position],[1,2,3,4,5])
        self.assertTrue(result['gripper_preserved']);self.assertTrue(m.HOLD.exists())

    def test_failed_feedback_never_reports_completion(self):
        self.rig.confirmed_pose.side_effect=ValueError('arm_reset_unconfirmed')
        with self.assertRaisesRegex(ValueError,'arm_reset_unconfirmed'):self.rig.reset_arm(None,20)
        self.assertEqual(self.rig.servos.publish.call_count,1)

    def test_dance_finishes_at_factory_home_instead_of_entry_pose(self):
        self.rig.read_joints.return_value=[550,550,430,450,600]
        self.rig.pulse.return_value=True
        self.rig.reset_arm=Mock(return_value={'gripper_preserved':True})
        result=m.Robot.dance(self.rig,None,30)
        self.rig.reset_arm.assert_called_once_with(None,30,preserve_grip=True)
        self.assertEqual(result['return_pose'],'factory_init')
        self.assertEqual(result['beats'],16)


if __name__=='__main__':unittest.main()
