from rclpy.clock import Clock

PARAM_OVERRIDES = {}     # set by the test before constructing a node
LOG = []                 # (level, text)


class _Param:
    def __init__(self, value):
        self.value = value


class _Logger:
    def _log(self, level, msg, **_kw):
        LOG.append((level, msg))

    def debug(self, m, **k): self._log('DEBUG', m, **k)
    def info(self, m, **k): self._log('INFO', m, **k)
    def warning(self, m, **k): self._log('WARN', m, **k)
    def warn(self, m, **k): self._log('WARN', m, **k)
    def error(self, m, **k): self._log('ERROR', m, **k)


class Node:
    def __init__(self, name):
        self._name = name
        self._params = {}
        self.subscriptions = []
        self.timers = []
        self._logger = _Logger()
        self._clock = Clock()

    def declare_parameter(self, name, value, descriptor=None):
        self._params[name] = PARAM_OVERRIDES.get(name, value)

    def get_parameter(self, name):
        return _Param(self._params[name])

    def create_subscription(self, msg_type, topic, cb, qos):
        self.subscriptions.append((topic, cb))

    def create_timer(self, period, cb, clock=None):
        self.timers.append((period, cb))

    def get_logger(self):
        return self._logger

    def get_clock(self):
        return self._clock

    def destroy_node(self):
        pass


# ---- additions for the Lab 3 action-server test ------------------------------------------
class _Pub:
    def __init__(self, topic):
        self.topic = topic
        self.sent = []
        self.subscribers = 1

    def publish(self, msg):
        self.sent.append(msg)

    def get_subscription_count(self):
        return self.subscribers


def _create_publisher(self, msg_type, topic, qos):
    pub = _Pub(topic)
    self.__dict__.setdefault('publishers', []).append(pub)
    return pub


def _create_subscription(self, msg_type, topic, cb, qos, callback_group=None):
    self.subscriptions.append((topic, cb))


def _create_timer(self, period, cb, callback_group=None, clock=None):
    self.timers.append((period, cb))


Node.create_publisher = _create_publisher
Node.create_subscription = _create_subscription
Node.create_timer = _create_timer


class _Client:
    backend = None        # test installs an object with call(request) -> future

    def __init__(self, name):
        self.name = name

    def wait_for_service(self, timeout_sec=None):
        return _Client.backend is not None

    def service_is_ready(self):
        return _Client.backend is not None

    def call_async(self, request):
        return _Client.backend.call(request)


def _create_client(self, srv_type, name, callback_group=None):
    return _Client(name)


Node.create_client = _create_client
