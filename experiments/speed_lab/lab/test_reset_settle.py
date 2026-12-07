import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/yzbot/aic_task'))
from aic_task.scene.reset_settle import settle_reset_localization


class ResetSettleTest(unittest.TestCase):
    def test_transient_tf_epoch_can_settle_without_relaxing_gate(self):
        clock=[0.];samples=iter([None,{'drifted':True},{'drifted':False}])
        def sync(pose,timeout):clock[0]+=.2;return True
        ok=settle_reset_localization(sync,lambda:next(samples),lambda:None,(0,0,0,0),
            clock=lambda:clock[0],sleep=lambda t:clock.__setitem__(0,clock[0]+t))
        self.assertTrue(ok)
    def test_permanent_drift_still_fails_closed(self):
        clock=[0.]
        def sync(pose,timeout):clock[0]+=.2;return True
        self.assertFalse(settle_reset_localization(sync,lambda:{'drifted':True},lambda:None,(0,0,0,0),
            budget=.6,clock=lambda:clock[0],sleep=lambda t:clock.__setitem__(0,clock[0]+t)))

if __name__=='__main__':unittest.main()
