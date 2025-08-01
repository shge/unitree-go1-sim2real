import sys
import time

sys.path.append("../lib/python/amd64")
import robot_interface as sdk

LOWLEVEL = 0xFF

if __name__ == "__main__":
    udp = sdk.UDP(LOWLEVEL, 8080, "192.168.123.10", 8007)
    cmd = sdk.LowCmd()
    state = sdk.LowState()
    udp.InitCmdData(cmd)

    print("Start printing sensor data...")
    while True:
        udp.GetRecv(state)
        print(state)
        print(f"Tick: {state.tick}")
        print(f"IMU RPY: {state.imu.rpy}")
        print(f"IMU Gyroscope: {state.imu.gyroscope}")
        print(f"IMU Accelerometer: {state.imu.accelerometer}")
        for j in range(3):
            print(f"Motor {j} Position: {state.motorState[j].q}")
            print(f"Motor {j} Velocity: {state.motorState[j].dq}")
            print(f"Motor {j} Estimated Torque: {state.motorState[j].tauEst}")
        print(f"Foot Force: {state.footForce}")
        print(f"Foot Force Estimated: {state.footForceEst}")
        print("-" * 40)
        time.sleep(0.1)
