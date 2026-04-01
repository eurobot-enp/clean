from subprocess import Popen, TimeoutExpired, DEVNULL
from os import setsid, killpg, getpgid
from signal import SIGTERM, SIGKILL

from enum import Enum

from logging import getLogger, basicConfig, DEBUG, INFO, WARNING, ERROR, CRITICAL

from time import sleep

basicConfig(
        filename="supervisor.log",
        filemode="w",  # "a" = append, "w" = overwrite
        level=DEBUG,
        format="%(asctime)s - %(name)s - %(levelname)s - %(message)s"
)

class ProcessState(Enum):
    """
    Classe of Possible States of Process            \\
    """
    # Initial
    Initalized                  = 0

    # Dead
    Stopped                     = 1
    Terminated                  = 2
    Killed                      = 3

    # Alive
    Working                     = 4
    FaultyWorking               = 5

class Process:
    """
    Class to Handle Process                         \\
    The Process have to be given by a launch file   \\
    """

    def __init__(self, name : str, package_dir_name : str, launch_filename : str, 
                logger = None, timeout : float = 10.0, restart_delay : float = 1.0, max_restart_times : int = 3, 
                has_to_start : bool = False):
        """
        Initialisation of the Process Class

        :param Self
        :param name: string containing the name of the instance (For logging)
        :param package_dir_name: string containing the name of Packages's Folder
        :param launch_dir_name: string containing the name of Launch file
        :param timeout: float timeout to check if process has been terminated properly

        :return None

        self.process_instance Attributes:
        stdin, stdout, stderr, pid, returncode
        """
        # Declareation of Variable
        self.name : str = name
        self.package_dir_name : str = package_dir_name
        self.launch_filename : str = launch_filename
        self.state = ProcessState.Initalized
        self.process_instance = None 
        self.timeout : float = timeout
        self.restart_delay : float = restart_delay
        self.max_restart_times : int = max_restart_times
        self.restart_times : int = 0
        self.log_file = open(f"{self.name}.log", "w")
        self.has_to_start : bool = has_to_start

        if logger is None:
            self.logger = getLogger(self.name)
            
        else:
            self.logger = logger
        
        # Logging
        self.logger.info(f"Initialization of Process Handler Executed Successfully")
        self.logger.debug(f"Process {self.name} =: Path: {self.package_dir_name}/launch/{self.launch_filename} | State : {self.state.value} | Timeout : {self.timeout}")
        
    def start(self, args = None) -> int:
        """
        Function that start the process \\
            N.B : to check if node has been started use self.watchDog()
        return: returncode
        0 : SUCCESS
        1 : FAIL
        """
        if not self.process_instance is None:
            self.logger.warning("Process Handler can not start the process, it is already started")
            return 0

        if self.restart_times > self.max_restart_times:
            self.logger.warning("Process Handler can not start the process, max number of restart reached")
            return 1

        cmd : list[str] = ["ros2", "launch", self.package_dir_name, self.launch_filename]

        # Starting the process with subprocess
        self.process_instance = Popen(
            cmd,
            stdout = self.log_file,
            preexec_fn=setsid)

        self.state = ProcessState.Working

        # Logging
        self.logger.info(f"Starting Request Executed Succesfully")
        self.logger.debug(f"Process {self.name} =:  State : {self.state.value} | Pid  : {self.process_instance.pid}")

        self.restart_times += 1
        return 0
    
    def watchdog(self) -> int:
        """
        Function to Update Process Status,have to be called periodically by Process Manager

        :return returncode
        0 : SUCCESS
        1 : Process not Started
        2 : Process Stopped by external request
        """
        # Sanity check
        if self.process_instance == None:
            self.logger.warning("Process not Started")
            return 1

        # is dead check
        if self.process_instance.poll() is not None:
            self.process_instance = None
            self.state = ProcessState.Stopped
            self.logger.warning("Process Stopped by external request")
            return 2

        return 0


    def terminate(self) -> int:
        """
        Function that terminates the process

        :return int returncode
        0 : SUCCESS
        1 : Process not started
        2 : Timeout Expired
        3 : Exception
        """
        # Sanity check
        if self.process_instance == None:
            self.logger.warning("Process not Started")
            return 1

        try:
            killpg(getpgid(self.process_instance.pid), SIGTERM)
            self.process_instance.wait(self.timeout)
        except TimeoutExpired:
            self.logger.warning("Timeout Expired, terminate Failed, Kill Requested")
            return self.kill()
        except Exception:
            self.logger.error("Terminate failed")
            return 3
        
        self.restart_times -= 1

        self.process_instance = None
        self.state = ProcessState.Terminated
        self.logger.info("Terminate fnished succesfully")

        # closing log files
        try:
            self.log_file.close()
        except:
            pass

        return 0

    def kill(self):
        """
        Function that kills the process

        :return int returncode
        0 : SUCCESS
        1 : Process not started
        2 : Timeout Expired
        3 : Exception
        """
        # Sanity check
        if self.process_instance == None:
            self.logger.warning("Process not Started")
            return 1

        try:
            killpg(getpgid(self.process_instance.pid), SIGKILL)
            self.process_instance.wait(self.timeout)
        except TimeoutExpired:
            self.logger.error(f"Timeout Expired, Kill Failed, please try: sudo kill {self.process_instance.pid}")
            return 2
        except Exception:
            self.logger.exception("Kill failed")
            return 3
        
        self.process_instance = None
        self.state = ProcessState.Killed
        self.logger.info("Kill finished succesfully")

        return 0

if __name__ == '__main__':
    pass

