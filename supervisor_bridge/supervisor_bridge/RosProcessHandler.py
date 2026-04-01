from ProcessHandler import Process

from abc import abstractmethod, ABC

class RosProcess(Process, ABC):
    def __init__(logger = None, timeout : float = 10.0):
        super().__init__("Imu", "imu_bridge", "imu.launch.py", logger=logger, timeout=timeout)

    """
    */ is_startable() is a fonction that checks a couple of condition and states if the node is startable:
    the meaning of startable is close to pingable but can be different in some contexte ex : EKF
    
    */ start_routine() is the routine that the node should perform for starting correctly
    
    */ is_okay() is a fonction that checks a couple of condition and states if the node is working correctly faultlessly

    */ recovery() is recovery fonctin in case of fault
    """
    @abstractmethod
    def is_startable(self) -> int:
        pass

    @abstractmethod
    def start_routine(self) -> int:
        pass

    @abstractmethod
    def is_okay(self) -> int:
        pass

    @abstractmethod
    def recovery(self) -> int:
        pass