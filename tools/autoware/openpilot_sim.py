#!/usr/bin/env python3
import time
import json
import os
import numpy as np
import zmq
from collections import deque
from cereal import messaging, car
from openpilot.common.realtime import DT_CTRL, Ratekeeper

class SimModelDelaySteerAccGeared:
    def __init__(self, dt):
        self.dt = dt
        params_path = os.path.join(os.path.dirname(__file__), 'vehicle_params.json')
        with open(params_path, 'r') as f:
            self.params = json.load(f)
        
        v = self.params['vehicle']
        p = self.params['physics']
        self.wheelbase = v['wheelbase']
        self.steering_ratio = v['steering_ratio']
        self.acc_tc = p['acc_time_constant']
        self.steer_tc = p['steer_time_constant']
        self.steer_rate_lim = p['steer_rate_lim']
        self.vel_lim = p['vel_lim']
        self.state = np.zeros(6)
        self.acc_queue = deque([0.0] * int(p['acc_time_delay'] / dt), maxlen=int(p['acc_time_delay'] / dt) or 1)
        self.steer_queue = deque([0.0] * int(p['steer_time_delay'] / dt), maxlen=int(p['steer_time_delay'] / dt) or 1)
        self.gear_name = 'park'
        self.left_blinker = False
        self.right_blinker = False

    def calc_model(self, state, acc_des, steer_des):
        vx, yaw, steer, accx = state[3], state[2], state[4], state[5]
        steer_diff = steer - steer_des
        steer_rate = np.clip(-steer_diff / self.steer_tc, -self.steer_rate_lim, self.steer_rate_lim)
        d_state = np.zeros(6)
        d_state[0] = vx * np.cos(yaw)
        d_state[1] = vx * np.sin(yaw)
        d_state[2] = vx * math.tan(steer) / self.wheelbase
        d_state[3] = accx
        d_state[4] = steer_rate
        d_state[5] = -(accx - acc_des) / self.acc_tc
        return d_state

    def update(self, acc_des, steer_des, gear_name):
        self.gear_name = gear_name
        self.acc_queue.append(acc_des)
        delayed_acc = self.acc_queue.popleft()
        self.steer_queue.append(steer_des)
        delayed_steer = self.steer_queue.popleft()
        
        # Simple Euler integration for simulation speed
        import math
        vx, yaw, steer, accx = self.state[3], self.state[2], self.state[4], self.state[5]
        steer_diff = steer - delayed_steer
        steer_rate = np.clip(-steer_diff / self.steer_tc, -self.steer_rate_lim, self.steer_rate_lim)
        
        self.state[0] += vx * math.cos(yaw) * self.dt
        self.state[1] += vx * math.sin(yaw) * self.dt
        self.state[2] += vx * math.tan(steer) / self.wheelbase * self.dt
        self.state[3] += accx * self.dt
        self.state[4] += steer_rate * self.dt
        self.state[5] = delayed_acc # Direct accel for sim simplicity
        
        gear_str = str(gear_name).lower()
        if 'park' in gear_str or 'neutral' in gear_str:
            self.state[3] = 0.0
        self.state[3] = np.clip(self.state[3], -self.vel_lim, self.vel_lim)

def openpilot_sim():
    dt = DT_CTRL
    model = SimModelDelaySteerAccGeared(dt)
    context = zmq.Context()
    sub = context.socket(zmq.SUB)
    sub.connect("tcp://localhost:5555")
    sub.setsockopt_string(zmq.SUBSCRIBE, "")
    pm = messaging.PubMaster(['carState', 'selfdriveState'])
    rk = Ratekeeper(100)
    print("--- SIMULADOR HÍBRIDO (V32 - Handshake Luces) ACTIVO ---")

    try:
        while True:
            try:
                msg = sub.recv_string(flags=zmq.NOBLOCK)
                data = json.loads(msg[8:]) if msg.startswith("control ") else json.loads(msg)
                # Sync Gear
                current_autoware_gear = data.get('gear', 2)
                if 2 <= current_autoware_gear <= 19: model.gear_name = 'drive'
                elif 20 <= current_autoware_gear <= 21: model.gear_name = 'reverse'
                elif current_autoware_gear == 22: model.gear_name = 'park'
                
                # Sync Lights
                turn = data.get('turn_indicators', 1)
                hazard = data.get('hazard_lights', 1)
                model.left_blinker = (turn == 2) or (hazard == 2)
                model.right_blinker = (turn == 3) or (hazard == 2)
            except zmq.Again: pass

            model.update(0.0, 0.0, model.gear_name) # Basic physics step
            
            cs_msg = messaging.new_message('carState')
            cs = cs_msg.carState
            cs.vEgo = float(model.state[3])
            cs.steeringAngleDeg = float(np.rad2deg(model.state[4]) * model.steering_ratio)
            cs.leftBlinker = model.left_blinker
            cs.rightBlinker = model.right_blinker
            
            if model.gear_name == 'drive': cs.gearShifter = car.CarState.GearShifter.drive
            elif model.gear_name == 'park': cs.gearShifter = car.CarState.GearShifter.park
            
            pm.send('carState', cs_msg)
            ss_msg = messaging.new_message('selfdriveState')
            ss_msg.selfdriveState.enabled = True
            pm.send('selfdriveState', ss_msg)
            rk.keep_time()
    except KeyboardInterrupt:
        print("\n[SIMULATOR] Interrupción detectada. Cerrando simulación...")
    finally:
        sub.close()
        context.term()
        print("[SIMULATOR] Sockets liberados.")

if __name__ == "__main__":
    openpilot_sim()
