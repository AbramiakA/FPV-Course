from ..flight_state import FlightState
from .arming import ArmingHandler
from .handler import FlightStateHandler
from .waiting_for_altitude import WaitingForAltitudeHandler
from .landing import LandingHandler
from .prearm_check import PrearmCheckHandler
from .setting_guided import SettingGuidedHandler
from .taking_off import TakingOffHandler
from .waiting_for_landing import WaitingForLandingHandler
from .waiting_for_system import WaitingForSystemHandler
from .planning import PlanningHandler
from .following_path import FollowingPathHandler
from .replanning import ReplanningHandler

HANDLERS: dict[FlightState, FlightStateHandler] = {
    FlightState.WAITING_FOR_SYSTEM: WaitingForSystemHandler(),
    FlightState.PREARM_CHECK: PrearmCheckHandler(),
    FlightState.SETTING_GUIDED: SettingGuidedHandler(),
    FlightState.ARMING: ArmingHandler(),
    FlightState.TAKING_OFF: TakingOffHandler(),
    FlightState.WAITING_FOR_ALTITUDE: WaitingForAltitudeHandler(),
    FlightState.LANDING: LandingHandler(),
    FlightState.WAITING_FOR_LANDING: WaitingForLandingHandler(),
    FlightState.PLANNING: PlanningHandler(),
    FlightState.FOLLOWING_PATH: FollowingPathHandler(),
    FlightState.REPLANNING: ReplanningHandler(),
}
