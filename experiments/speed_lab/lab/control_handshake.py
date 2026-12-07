"""Do not fire volatile control topics before DDS reader discovery."""


def publish_discovered(publisher,message,wait,timeout=10.):
    if not wait(lambda:publisher.get_subscription_count()>0,timeout):
        return False
    publisher.publish(message)
    return True
