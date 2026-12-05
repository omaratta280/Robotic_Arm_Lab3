"""Base class for strict message stand-ins: assigning a field that the real ROS message
does not have raises AttributeError (catches misspelled field names in the code under test)."""


class Msg:
    __slots__ = ()
    _defaults = {}

    def __init__(self, **kwargs):
        for name in self.__slots__:
            default = self._defaults.get(name)
            object.__setattr__(self, name, default() if callable(default) else default)
        for k, v in kwargs.items():
            setattr(self, k, v)
