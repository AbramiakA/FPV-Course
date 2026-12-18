from enum import Enum, auto


class FlightState(Enum):
    WAITING_FOR_SYSTEM = auto()
    PREARM_CHECK = auto()
    SETTING_GUIDED = auto()
    ARMING = auto()
    TAKING_OFF = auto()
    WAITING_FOR_ALTITUDE = auto()
    PLANNING = auto()
    FOLLOWING_PATH = auto()
    REPLANNING = auto()
    LANDING = auto()
    WAITING_FOR_LANDING = auto()
    FINISHED = auto()
    ERROR = auto()
