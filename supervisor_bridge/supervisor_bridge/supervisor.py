#!/usr/bin/python3.12

from time import sleep
import ProcessHandler 

    
imu_process = ProcessHandler.Process("Imu", "imu_bridge", "imu.launch.py")


if __name__ == "__main__":
    try:
        imu_process.start()
        while imu_process.watchdog() == 0:
            print("Happy !")
            sleep(1)
    except KeyboardInterrupt:
        print("[KeyboardInterrupt]: SIGINT received")
    finally:
        imu_process.terminate()