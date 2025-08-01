#!/usr/bin/python

import math
import sys
import time

sys.path.append("../lib/python/amd64")
import robot_interface as sdk

if __name__ == "__main__":

    d = {
        "FR_0": 0,
        "FR_1": 1,
        "FR_2": 2,
        "FL_0": 3,
        "FL_1": 4,
        "FL_2": 5,
        "RR_0": 6,
        "RR_1": 7,
        "RR_2": 8,
        "RL_0": 9,
        "RL_1": 10,
        "RL_2": 11,
    }
    PosStopF = math.pow(10, 9)
    VelStopF = 16000.0
    HIGHLEVEL = 0xEE
    LOWLEVEL = 0xFF

    udp = sdk.UDP(LOWLEVEL, 8080, "192.168.123.10", 8007)
    safe = sdk.Safety(sdk.LeggedType.Go1)

    cmd = sdk.LowCmd()
    state = sdk.LowState()
    udp.InitCmdData(cmd)

    Tpi = 0
    motiontime = 0
    while True:
        time.sleep(0.002)
        motiontime += 1

        # print(motiontime)
        # print(state.imu.rpy[0])

        udp.Recv()
        udp.GetRecv(state)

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

        if motiontime >= 500:
            speed = 2 * math.sin(3 * math.pi * Tpi / 2000.0)

            # cmd.motorCmd[d['FL_2']].q = PosStopF
            cmd.motorCmd[d["FL_2"]].q = 0
            cmd.motorCmd[d["FL_2"]].dq = speed
            cmd.motorCmd[d["FL_2"]].Kp = 0
            cmd.motorCmd[d["FL_2"]].Kd = 4
            cmd.motorCmd[d["FL_2"]].tau = 0.0

            Tpi += 1

        if motiontime > 10:
            safe.PowerProtect(cmd, state, 1)

        udp.SetSend(cmd)
        udp.Send()
