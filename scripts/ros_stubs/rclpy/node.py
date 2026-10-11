class _Log:
    quiet = False
    def __init__(s, name): s.name = name
    def info(s, m):
        if not _Log.quiet: print('[%s] %s' % (s.name, m))
    warn = info
    def error(s, m): print('[%s] ERROR %s' % (s.name, m))
class _Time:
    def to_msg(s): return None
class _Clock:
    def now(s): return _Time()
class Pub:
    def __init__(s, node, topic): s.node, s.topic = node, topic
    def publish(s, msg):
        if Node.WORLD is not None: Node.WORLD.on_publish(s.node, s.topic, msg)
class Future:
    def __init__(s, r): s._r = r
    def done(s): return True
    def result(s): return s._r
class Client:
    def __init__(s, node, topic): s.node, s.topic = node, topic
    def wait_for_service(s): pass
    def service_is_ready(s): return True
    def call_async(s, req): return Future(Node.WORLD.on_service(s.node, s.topic, req))
class Node:
    WORLD = None
    def __init__(s, name):
        s.node_name = name; s.subs = {}; s.timers = []
        if Node.WORLD is not None: Node.WORLD.register(s)
    def get_logger(s): return _Log(s.node_name)
    def get_clock(s): return _Clock()
    def create_subscription(s, typ, topic, cb, qos): s.subs[topic] = cb
    def create_publisher(s, typ, topic, qos): return Pub(s, topic)
    def create_timer(s, period, cb): s.timers.append([period, cb, 0.0])
    def create_client(s, typ, topic): return Client(s, topic)
    def destroy_node(s): pass
