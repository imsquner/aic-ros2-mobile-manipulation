import unittest
from control_handshake import publish_discovered


class HandshakeTest(unittest.TestCase):
    def test_does_not_publish_before_reader_discovery(self):
        class Pub:
            ready=False;sent=False
            def get_subscription_count(self):return int(self.ready)
            def publish(self,msg):self.sent=self.ready
        p=Pub()
        def wait(predicate,timeout):
            self.assertFalse(predicate());p.ready=True;return predicate()
        self.assertTrue(publish_discovered(p,True,wait));self.assertTrue(p.sent)
    def test_absent_reader_does_not_send(self):
        class Pub:
            def get_subscription_count(self):return 0
            def publish(self,msg):raise AssertionError('must not publish')
        self.assertFalse(publish_discovered(Pub(),True,lambda *a:False))

if __name__=='__main__':unittest.main()
