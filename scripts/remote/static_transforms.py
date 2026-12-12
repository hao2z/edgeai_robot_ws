"""Keep a complete native static TF sample across multi-writer DDS bridges."""


def retain_static_transforms(node):
    from rclpy.clock import Clock
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from tf2_msgs.msg import TFMessage
    from tf2_ros import StaticTransformBroadcaster

    cache = {}
    broadcaster = StaticTransformBroadcaster(node)

    def receive(message):
        # Also receives our own aggregate. Merging does not publish, so neither
        # DDS nor Zenoh gets a republish loop. Dynamic TF is never touched.
        for transform in message.transforms:
            cache[transform.child_frame_id] = transform

    def publish():
        if cache:
            broadcaster.sendTransform(list(cache.values()))

    subscription = node.create_subscription(TFMessage, '/tf_static', receive,
        QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    timer = node.create_timer(2., publish, clock=Clock())
    return cache, broadcaster, subscription, timer
