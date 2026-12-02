#!/usr/bin/env python3

"""
Crazyflie Software-In-The-Loop Wrapper that uses the firmware Python bindings.

    2022 - Wolfgang Hönig (TU Berlin)
"""
from __future__ import annotations

import functools

import cffirmware as firm
import numpy as np
from transforms3d.euler import quat2euler
from transforms3d.quaternions import mat2quat

from . import sim_data_types


class TrajectoryPolynomialPiece:

    def __init__(self, poly_x, poly_y, poly_z, poly_yaw, duration):
        self.poly_x = poly_x
        self.poly_y = poly_y
        self.poly_z = poly_z
        self.poly_yaw = poly_yaw
        self.duration = duration


def copy_svec(v):
    return firm.mkvec(v.x, v.y, v.z)


def _high_level(method):
    """A high-level command. While streamed setpoints hold the priority the firmware still plans it, from the state
    estimate (its stopped planner keeps the last setpoint at the estimate), but uses its setpoints only after
    notifySetpointsStop(); a streamed setpoint before that stops the plan again."""
    @functools.wraps(method)
    def wrapper(self, *args, **kwargs):
        if not self.stream_latched:
            return method(self, *args, **kwargs)
        self.cmdHl_pos = copy_svec(self.state.position)
        self.cmdHl_vel = copy_svec(self.state.velocity)
        self.cmdHl_yaw = np.radians(self.state.attitude.yaw)
        if not self._warned_ignored:
            print(f'[{self.name}] {method.__name__}() planned, waiting: streamed setpoints hold the priority '
                  'until notifySetpointsStop()', flush=True)
            self._warned_ignored = True
        self.mode = CrazyflieSIL.MODE_HIGH_POLY
        try:
            return method(self, *args, **kwargs)
        finally:
            self.mode = CrazyflieSIL.MODE_LOW_FULLSTATE
    return wrapper


class CrazyflieSIL:

    # Flight modes.
    MODE_IDLE = 0
    MODE_HIGH_POLY = 1
    MODE_LOW_FULLSTATE = 2
    MODE_LOW_POSITION = 3
    MODE_LOW_VELOCITY = 4

    # The firmware's commander watchdog for streamed setpoints (supervisor.c): after 0.5 s without one the
    # supervisor levels the drone out (keeps z, roll and pitch 0), after 2 s it cuts the motors and stays
    # in that exception until a reboot.
    STREAM_WDT_LEVEL_OUT_S = 0.5
    STREAM_WDT_SHUTDOWN_S = 2.0

    def __init__(self, name, initialPosition, controller_name, time_func):
        # Core.
        self.name = name
        self.groupMask = 0
        self.initialPosition = np.array(initialPosition)
        self.time_func = time_func

        # Commander.
        self.mode = CrazyflieSIL.MODE_IDLE
        self.planner = firm.planner()
        firm.plan_init(self.planner)
        self.trajectories = {}

        # previous state for HL commander
        self.cmdHl_pos = firm.mkvec(*initialPosition)
        self.cmdHl_vel = firm.vzero()
        self.cmdHl_yaw = 0

        # current setpoint
        self.setpoint = firm.setpoint_t()

        # Streamed-setpoint priority, as the firmware has it (commander.c, Lorite fork 2026-12-02): a
        # streamed setpoint outranks the high-level commander and stops its planner. A high-level
        # command during the stream is planned, but its setpoints wait for notifySetpointsStop(), and
        # the next streamed setpoint stops that plan again. notifySetpointsStop() hands back to the
        # planner as it is: a stopped one means motors off until the next high-level command. Before
        # this the simulator flew a land() at once, so it hid both failures.
        self.stream_latched = False
        self.stream_t = None
        self.wdt_shutdown = False
        self._warned_ignored = False

        # streamloss of the Lorite crazyflie-firmware (stream_loss_land.c, branch lorite/stream-loss-land,
        # 2026-12-02): a stream of position setpoints older than lossMs hands over to a high-level landing at
        # landVel, and streamed setpoints are dropped until the host sends notifySetpointsStop or a takeoff
        # (not at touchdown: a host that still streams would make the landed drone take off). Off by default here, like
        # the flight build without it; on with the firmware parameter streamloss.enable (setFirmwareParam).
        self.stream_loss_enable = False
        self.stream_loss_ms = 400
        self.stream_loss_land_vel = 0.25
        self.stream_loss_active = False
        self.stream_loss_count = 0

        # latest sensor values.
        self.state = firm.state_t()
        self.state.position.x = self.initialPosition[0]
        self.state.position.y = self.initialPosition[1]
        self.state.position.z = self.initialPosition[2]
        self.state.velocity.x = 0
        self.state.velocity.y = 0
        self.state.velocity.z = 0
        self.state.attitude.roll = 0
        self.state.attitude.pitch = -0  # WARNING: this is in the legacy coordinate system
        self.state.attitude.yaw = 0

        self.sensors = firm.sensorData_t()
        self.sensors.gyro.x = 0
        self.sensors.gyro.y = 0
        self.sensors.gyro.z = 0

        # current controller output
        self.control = firm.control_t()
        self.motors_thrust_uncapped = firm.motors_thrust_uncapped_t()
        self.motors_thrust_pwm = firm.motors_thrust_pwm_t()

        self.controller_name = controller_name

        # set up controller
        if controller_name == 'none':
            self.controller = None
        elif controller_name == 'pid':
            firm.controllerPidInit()
            self.controller = firm.controllerPid
        elif controller_name == 'mellinger':
            self.mellinger_control = firm.controllerMellinger_t()
            firm.controllerMellingerInit(self.mellinger_control)
            self.controller = firm.controllerMellinger
        elif controller_name == 'brescianini':
            firm.controllerBrescianiniInit()
            self.controller = firm.controllerBrescianini
        else:
            raise ValueError('Unknown controller {}'.format(controller_name))

    def setGroupMask(self, groupMask):
        self.groupMask = groupMask

    @_high_level
    def takeoff(self, targetHeight, duration, groupMask=0):
        self.stream_loss_active = False   # streamLossLandClear: a new flight
        if self._isGroup(groupMask):
            self.mode = CrazyflieSIL.MODE_HIGH_POLY
            targetYaw = 0.0
            firm.plan_takeoff(
                self.planner,
                self.cmdHl_pos,
                self.cmdHl_yaw,
                targetHeight, targetYaw, duration, self.time_func())

    @_high_level
    def land(self, targetHeight, duration, groupMask=0):
        if self._isGroup(groupMask):
            self.mode = CrazyflieSIL.MODE_HIGH_POLY
            targetYaw = 0.0
            firm.plan_land(
                self.planner,
                self.cmdHl_pos,
                self.cmdHl_yaw,
                targetHeight, targetYaw, duration, self.time_func())

    # def stop(self, groupMask = 0):
    #     if self._isGroup(groupMask):
    #         self.mode = CrazyflieSIL.MODE_IDLE
    #         firm.plan_stop(self.planner)

    @_high_level
    def goTo(self, goal, yaw, duration, relative=False, groupMask=0):
        if self._isGroup(groupMask):
            if self.mode != CrazyflieSIL.MODE_HIGH_POLY:
                # We need to update to the latest firmware that has go_to_from.
                raise ValueError('goTo from low-level modes not yet supported.')
            self.mode = CrazyflieSIL.MODE_HIGH_POLY
            try:
                firm.plan_go_to(
                    self.planner,
                    relative,
                    False,
                    firm.mkvec(*goal),
                    yaw, duration, self.time_func())
            except TypeError:
                message = ('Warning: Your Crazyflie firmware is outdated. '
                           ' Please update to the latest version.')
                print(message)
                firm.plan_go_to(
                    self.planner,
                    relative,
                    firm.mkvec(*goal),
                    yaw, duration, self.time_func())

    def uploadTrajectory(self,
                         trajectoryId: int,
                         pieceOffset: int,
                         pieces: list[TrajectoryPolynomialPiece]):
        traj = firm.piecewise_traj()
        traj.t_begin = 0
        traj.timescale = 1.0
        traj.shift = firm.mkvec(0, 0, 0)
        traj.n_pieces = len(pieces)
        traj.pieces = firm.poly4d_malloc(traj.n_pieces)
        for i, piece in enumerate(pieces):
            fwpiece = firm.piecewise_get(traj, i)
            fwpiece.duration = piece.duration
            for coef in range(0, 8):
                firm.poly4d_set(fwpiece, 0, coef, piece.poly_x[coef])
                firm.poly4d_set(fwpiece, 1, coef, piece.poly_y[coef])
                firm.poly4d_set(fwpiece, 2, coef, piece.poly_z[coef])
                firm.poly4d_set(fwpiece, 3, coef, piece.poly_yaw[coef])
        self.trajectories[trajectoryId] = traj

    @_high_level
    def startTrajectory(self,
                        trajectoryId: int,
                        timescale: float = 1.0,
                        reverse: bool = False,
                        relative: bool = True,
                        groupMask: int = 0):
        if self._isGroup(groupMask):
            self.mode = CrazyflieSIL.MODE_HIGH_POLY
            traj = self.trajectories[trajectoryId]
            traj.t_begin = self.time_func()
            traj.timescale = timescale
            startfrom = self.cmdHl_pos
            firm.plan_start_trajectory(self.planner, traj, reverse, relative, startfrom)

    def notifySetpointsStop(self, remainValidMillisecs=100):
        """Hand back to the high-level commander (commanderRelaxPriority). The firmware ignores
        remainValidMillisecs since the push-based high-level commander (bitcraze #903, 2022): the
        stopped planner sends a null setpoint at once, so the drone falls until a land() or goTo()."""
        self.stream_loss_active = False   # streamLossLandClear: the host ended its stream
        if not self.stream_latched:
            return
        self.stream_latched = False
        self._warned_ignored = False
        self.mode = CrazyflieSIL.MODE_HIGH_POLY
        self.cmdHl_pos = copy_svec(self.state.position)   # crtpCommanderHighLevelTellState
        self.cmdHl_vel = copy_svec(self.state.velocity)
        self.cmdHl_yaw = np.radians(self.state.attitude.yaw)

    def setFirmwareParam(self, group, name, value):
        """The firmware parameters the simulator models. Returns False for any other."""
        if group != 'streamloss':
            return False
        if name == 'enable':
            self.stream_loss_enable = bool(int(value))
        elif name == 'lossMs':
            self.stream_loss_ms = int(value)
        elif name == 'landVel':
            self.stream_loss_land_vel = float(value)
        else:
            return False
        return True

    def cmdFullState(self, pos, vel, acc, yaw, omega):
        if self.stream_loss_active:
            return   # commanderSetSetpoint drops streamed setpoints while a lost stream lands
        self.stream_latched = True
        self.stream_t = self.time_func()
        firm.plan_stop(self.planner)   # commanderSetSetpoint stops the planner on every streamed setpoint
        self.mode = CrazyflieSIL.MODE_LOW_FULLSTATE
        self.setpoint.position.x = pos[0]
        self.setpoint.position.y = pos[1]
        self.setpoint.position.z = pos[2]
        self.setpoint.velocity.x = vel[0]
        self.setpoint.velocity.y = vel[1]
        self.setpoint.velocity.z = vel[2]
        self.setpoint.attitude.yaw = np.degrees(yaw)
        self.setpoint.attitudeRate.roll = np.degrees(omega[0])
        self.setpoint.attitudeRate.pitch = np.degrees(omega[1])
        self.setpoint.attitudeRate.yaw = np.degrees(omega[2])
        self.setpoint.mode.x = firm.modeAbs
        self.setpoint.mode.y = firm.modeAbs
        self.setpoint.mode.z = firm.modeAbs
        self.setpoint.mode.roll = firm.modeDisable
        self.setpoint.mode.pitch = firm.modeDisable
        self.setpoint.mode.yaw = firm.modeAbs
        self.setpoint.mode.quat = firm.modeDisable
        self.setpoint.acceleration.x = acc[0]
        self.setpoint.acceleration.y = acc[1]
        self.setpoint.acceleration.z = acc[2]

        self.cmdHl_pos = copy_svec(self.setpoint.position)
        self.cmdHl_vel = copy_svec(self.setpoint.velocity)
        self.cmdHl_yaw = yaw

    # def cmdPosition(self, pos, yaw = 0):
    #     self.mode = CrazyflieSIL.MODE_LOW_POSITION
    #     self.setState.pos = firm.mkvec(*pos)
    #     self.setState.yaw = yaw
    #     # TODO: should we set vel, acc, omega to zero, or rely on modes to not read them?

    # def cmdVelocityWorld(self, vel, yawRate):
    #     self.mode = CrazyflieSIL.MODE_LOW_VELOCITY
    #     self.setState.vel = firm.mkvec(*vel)
    #     self.setState.omega = firm.mkvec(0.0, 0.0, yawRate)
    #     # TODO: should we set pos, acc, yaw to zero, or rely on modes to not read them?

    # def cmdStop(self):
    #     # TODO: set mode to MODE_IDLE?
    #     pass

    def getSetpoint(self):
        if self.mode == CrazyflieSIL.MODE_HIGH_POLY:
            # See logic in crtp_commander_high_level.c
            ev = firm.plan_current_goal(self.planner, self.time_func())
            if firm.is_traj_eval_valid(ev):
                self.setpoint.position.x = ev.pos.x
                self.setpoint.position.y = ev.pos.y
                self.setpoint.position.z = ev.pos.z
                self.setpoint.velocity.x = ev.vel.x
                self.setpoint.velocity.y = ev.vel.y
                self.setpoint.velocity.z = ev.vel.z
                self.setpoint.attitude.yaw = np.degrees(ev.yaw)
                self.setpoint.attitudeRate.roll = np.degrees(ev.omega.x)
                self.setpoint.attitudeRate.pitch = np.degrees(ev.omega.y)
                self.setpoint.attitudeRate.yaw = np.degrees(ev.omega.z)
                self.setpoint.mode.x = firm.modeAbs
                self.setpoint.mode.y = firm.modeAbs
                self.setpoint.mode.z = firm.modeAbs
                self.setpoint.mode.roll = firm.modeDisable
                self.setpoint.mode.pitch = firm.modeDisable
                self.setpoint.mode.yaw = firm.modeAbs
                self.setpoint.mode.quat = firm.modeDisable
                self.setpoint.acceleration.x = ev.acc.x
                self.setpoint.acceleration.y = ev.acc.y
                self.setpoint.acceleration.z = ev.acc.z

                self.cmdHl_pos = copy_svec(ev.pos)
                self.cmdHl_vel = copy_svec(ev.vel)
                self.cmdHl_yaw = ev.yaw

        return self._fwsetpoint_to_sim_data_types_state(self.setpoint)

        # # else:
        #     # return self._fwstate_to_sim_data_types_state(self.setState)
        # setState = firm.traj_eval(self.setState)
        # if not firm.is_traj_eval_valid(setState):
        #     return self._fwstate_to_sim_data_types_state(self.state)

        # if self.mode == CrazyflieSIL.MODE_IDLE:
        #     return self._fwstate_to_sim_data_types_state(self.state)

        # self.state = setState
        # return self._fwstate_to_sim_data_types_state(setState)

    def setState(self, state: sim_data_types.State):
        self.state.position.x = state.pos[0]
        self.state.position.y = state.pos[1]
        self.state.position.z = state.pos[2]

        self.state.velocity.x = state.vel[0]
        self.state.velocity.y = state.vel[1]
        self.state.velocity.z = state.vel[2]

        rpy = np.degrees(quat2euler(state.quat, axes='rxyz'))
        # Note, legacy coordinate system, so invert pitch
        self.state.attitude.roll = rpy[0]
        self.state.attitude.pitch = -rpy[1]
        self.state.attitude.yaw = rpy[2]

        self.state.attitudeQuaternion.w = state.quat[0]
        self.state.attitudeQuaternion.x = state.quat[1]
        self.state.attitudeQuaternion.y = state.quat[2]
        self.state.attitudeQuaternion.z = state.quat[3]

        # omega is part of sensors, not of the state
        self.sensors.gyro.x = np.degrees(state.omega[0])
        self.sensors.gyro.y = np.degrees(state.omega[1])
        self.sensors.gyro.z = np.degrees(state.omega[2])

        # TODO: state technically also has acceleration, but sim_data_types does not

    def executeController(self):
        if self.controller is None:
            return None

        if self.mode == CrazyflieSIL.MODE_IDLE or self.wdt_shutdown:
            return sim_data_types.Action([0, 0, 0, 0])
        if self.mode == CrazyflieSIL.MODE_HIGH_POLY and firm.plan_is_stopped(self.planner):
            # The stopped planner's null setpoint, and it keeps its last setpoint at the state estimate, so the next
            # land() or goTo() starts where the drone is (crtpCommanderHighLevelGetSetpoint).
            self.cmdHl_pos = copy_svec(self.state.position)
            self.cmdHl_vel = copy_svec(self.state.velocity)
            self.cmdHl_yaw = np.radians(self.state.attitude.yaw)
            return sim_data_types.Action([0, 0, 0, 0])

        time_in_seconds = self.time_func()
        if (self.stream_loss_enable and not self.stream_loss_active and self.stream_latched
                and self.mode == CrazyflieSIL.MODE_LOW_FULLSTATE
                and time_in_seconds - self.stream_t > self.stream_loss_ms / 1000.0):
            # streamLossLandUpdate: relax the priority, then land from the estimate (crtpCommanderHighLevelLand
            # WithVelocity to 0.05 m). The stream is cmdFullState, so x, y and z are absolute positions.
            print(f'[{self.name}] stream of position setpoints lost for '
                  f'{(time_in_seconds - self.stream_t) * 1000:.0f} ms: landing (streamloss)', flush=True)
            self.notifySetpointsStop()
            self.stream_loss_active = True   # after the notify, which is the host's way to clear it
            self.stream_loss_count += 1
            height = 0.05
            duration = max(abs(self.cmdHl_pos.z - height) / max(self.stream_loss_land_vel, 1e-3), 0.1)
            firm.plan_land(self.planner, self.cmdHl_pos, self.cmdHl_yaw, height, self.cmdHl_yaw, duration,
                           time_in_seconds)
            self.getSetpoint()
        if self.stream_latched and self.mode == CrazyflieSIL.MODE_LOW_FULLSTATE:
            age = time_in_seconds - self.stream_t
            if age > CrazyflieSIL.STREAM_WDT_SHUTDOWN_S:
                print(f'[{self.name}] no streamed setpoint for {age:.2f} s: the supervisor cuts the motors '
                      '(latched until a restart)', flush=True)
                self.wdt_shutdown = True
                return sim_data_types.Action([0, 0, 0, 0])
            if age > CrazyflieSIL.STREAM_WDT_LEVEL_OUT_S:
                # supervisorOverrideSetpoint in supervisorStateWarningLevelOut: keep z, level the attitude.
                self.setpoint.mode.x = firm.modeDisable
                self.setpoint.mode.y = firm.modeDisable
                self.setpoint.mode.roll = firm.modeAbs
                self.setpoint.mode.pitch = firm.modeAbs
                self.setpoint.mode.yaw = firm.modeVelocity
                self.setpoint.attitude.roll = 0
                self.setpoint.attitude.pitch = 0
                self.setpoint.attitudeRate.yaw = 0
        # ticks is essentially the time in milliseconds as an integer
        tick = int(time_in_seconds * 1000)
        if self.controller_name != 'mellinger':
            self.controller(self.control, self.setpoint, self.sensors, self.state, tick)
        else:
            self.controller(
                self.mellinger_control,
                self.control,
                self.setpoint,
                self.sensors,
                self.state,
                tick)
        return self._fwcontrol_to_sim_data_types_action()

    # 'private' methods
    def _isGroup(self, groupMask):
        return groupMask == 0 or (self.groupMask & groupMask) > 0

    def _fwcontrol_to_sim_data_types_action(self):

        firm.powerDistribution(self.control, self.motors_thrust_uncapped)
        firm.powerDistributionCap(self.motors_thrust_uncapped, self.motors_thrust_pwm)

        # self.motors_thrust_pwm.motors.m{1,4} contain the PWM
        # convert PWM -> RPM
        def pwm_to_rpm(pwm):
            # polyfit using data and scripts from https://github.com/IMRCLab/crazyflie-system-id
            if pwm < 10000:
                return 0
            p = [3.26535711e-01, 3.37495115e+03]
            return np.polyval(p, pwm)

        def pwm_to_force(pwm):
            # polyfit using data and scripts from https://github.com/IMRCLab/crazyflie-system-id
            p = [1.71479058e-09,  8.80284482e-05, -2.21152097e-01]
            force_in_grams = np.polyval(p, pwm)
            force_in_newton = force_in_grams * 9.81 / 1000.0
            return np.maximum(force_in_newton, 0)

        return sim_data_types.Action(
            [pwm_to_rpm(self.motors_thrust_pwm.motors.m1),
             pwm_to_rpm(self.motors_thrust_pwm.motors.m2),
             pwm_to_rpm(self.motors_thrust_pwm.motors.m3),
             pwm_to_rpm(self.motors_thrust_pwm.motors.m4)])

    @staticmethod
    def _fwsetpoint_to_sim_data_types_state(fwsetpoint):
        pos = np.array([fwsetpoint.position.x, fwsetpoint.position.y, fwsetpoint.position.z])
        vel = np.array([fwsetpoint.velocity.x, fwsetpoint.velocity.y, fwsetpoint.velocity.z])
        acc = np.array([
            fwsetpoint.acceleration.x,
            fwsetpoint.acceleration.y,
            fwsetpoint.acceleration.z])
        omega = np.radians(np.array([
            fwsetpoint.attitudeRate.roll,
            fwsetpoint.attitudeRate.pitch,
            fwsetpoint.attitudeRate.yaw]))

        if fwsetpoint.mode.quat == firm.modeDisable:
            # compute rotation based on differential flatness
            thrust = acc + np.array([0, 0, 9.81])
            z_body = thrust / np.linalg.norm(thrust)
            yaw = np.radians(fwsetpoint.attitude.yaw)
            x_world = np.array([np.cos(yaw), np.sin(yaw), 0])
            y_body = np.cross(z_body, x_world)
            # Mathematically not needed. This addresses numerical issues to ensure R is orthogonal
            y_body /= np.linalg.norm(y_body)
            x_body = np.cross(y_body, z_body)
            # Mathematically not needed. This addresses numerical issues to ensure R is orthogonal
            x_body /= np.linalg.norm(x_body)
            R = np.column_stack([x_body, y_body, z_body])
            quat = mat2quat(R)
        else:
            quat = fwsetpoint.attitudeQuaternion

        return sim_data_types.State(pos, vel, quat, omega)
