#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Serial GUI for phased PSU control, current monitoring and voltage plotting."""

from __future__ import annotations

import datetime as dt
import math
import queue
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

import serial

try:
    from serial.tools import list_ports
    SERIAL_PORT_ENUM_AVAILABLE = True
except Exception:
    SERIAL_PORT_ENUM_AVAILABLE = False


class PowerController:

    CH_VIN = 1
    CH_VCAP = 2
    CH_VEXT = 3

    VIN_MAX = 30.0
    VCAP_MAX = 40.0
    VEXT_MAX = 10.0

    OVERSHOOT_MARGIN = 2.0
    OVERSHOOT_DISABLED = 999

    def __init__(self, port, baudrate=19200, timeout=1):
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.ser = None
        self.current_channel = None
        self.hw_ovp_supported = False
        self._lock = threading.RLock()
        self._last_voltage_set = {}

    # ==================================================
    # Connection
    # ==================================================

    def connect(self):
        self.ser = serial.Serial(
            port=self.port,
            baudrate=self.baudrate,
            bytesize=8,
            parity='N',
            stopbits=1,
            timeout=self.timeout
        )
        if not self.ser.is_open:
            raise RuntimeError("Power supply open failed")
        self.ser.reset_input_buffer()
        self.ser.reset_output_buffer()
        self.ser.write(b"*IDN?\n")
        self.ser.flush()
        resp = self.ser.readline().decode(errors='replace').strip()
        if not resp:
            self.ser.close()
            raise RuntimeError(
                f"No device responding on {self.port} @ {self.baudrate}bps. "
                f"Check COM port / baud rate / power supply ON."
            )
        self.current_channel = None
        time.sleep(0.1)
        self.ser.write(b"SYST:REM\n")
        self.ser.flush()
        time.sleep(0.2)
        self.ser.write(b"*RST\n")
        self.ser.flush()
        time.sleep(0.3)
        self._clear_error_queue()
        self._detect_features()
        print(f"[PSU] Connected {self.port} -> {resp[:50]}")

    def disconnect(self):
        if self.ser:
            self.ser.close()
            self.ser = None
            self.current_channel = None
            print("[PSU] Disconnected")

    @property
    def is_connected(self):
        return self.ser is not None and self.ser.is_open

    # ==================================================
    # Basic SCPI
    # ==================================================

    def write(self, cmd):
        if self.ser is None:
            raise RuntimeError("Power supply not connected")
        with self._lock:
            self.ser.write((cmd + "\n").encode())

    def query(self, cmd):
        with self._lock:
            self.write(cmd)
            return self.ser.readline().decode().strip()

    def _check_error(self):
        resp = self.query("SYST:ERR?")
        if not resp.startswith('0'):
            raise RuntimeError(f"PSU SCPI Error: {resp}")
        return resp

    def _clear_error_queue(self):
        while True:
            resp = self.query("SYST:ERR?")
            if resp.startswith('0'):
                break

    def identify(self):
        return self.query("*IDN?")

    def _detect_features(self):
        try:
            self._clear_error_queue()
            self.write(f"INST:NSEL {self.CH_VIN}")
            self.write("OVP:VAL?")
            self.ser.flush()
            raw = self.ser.read(200).decode(errors='replace').strip()
            self._clear_error_queue()
            float(raw)
            self.hw_ovp_supported = True
        except Exception:
            self.hw_ovp_supported = False
            try:
                self._clear_error_queue()
            except Exception:
                pass

    # ==================================================
    # Channel
    # ==================================================

    def select_channel(self, channel):
        if channel not in (1, 2, 3):
            raise ValueError("Channel must be 1~3")
        with self._lock:
            if channel == self.current_channel:
                return
            self.write(f"INST:NSEL {channel}")
            self.current_channel = channel

    # ==================================================
    # Output
    # ==================================================

    def _output_on(self, channel):
        with self._lock:
            self.select_channel(channel)
            self.write("CHAN:OUTP ON")
            self._check_error()

    def output_off(self, channel):
        with self._lock:
            self.select_channel(channel)
            self.write("CHAN:OUTP OFF")
            self._check_error()

    def initialize_outputs(self):
        """Disable all outputs before clearing their voltage setpoints."""
        with self._lock:
            for channel in (self.CH_VIN, self.CH_VCAP, self.CH_VEXT):
                self.output_off(channel)
            for channel in (self.CH_VIN, self.CH_VCAP, self.CH_VEXT):
                self._set_voltage(channel, 0.0)

    # ==================================================
    # Voltage
    # ==================================================

    def _channel_voltage_limit(self, channel):
        if channel == self.CH_VIN:
            return self.VIN_MAX
        if channel == self.CH_VCAP:
            return self.VCAP_MAX
        if channel == self.CH_VEXT:
            return self.VEXT_MAX
        raise ValueError(f"Unknown channel {channel}")

    def _set_voltage(self, channel, voltage):
        vmax = self._channel_voltage_limit(channel)
        if voltage < 0 or voltage > vmax:
            raise ValueError(
                f"Voltage {voltage}V out of range for CH{channel} "
                f"(0 ~ {vmax}V)"
            )
        with self._lock:
            self.select_channel(channel)
            self.write(f"VOLT {voltage}")
            self._last_voltage_set[channel] = time.monotonic()
            self._check_error()
            actual = float(self.query("VOLT?"))
        if abs(actual - voltage) > 0.05:
            raise RuntimeError(
                f"Setpoint mismatch CH{channel} "
                f"Target={voltage}V PSU={actual}V"
            )

    def _get_voltage_setpoint(self, channel):
        with self._lock:
            self.select_channel(channel)
            return float(self.query("VOLT?"))

    # ==================================================
    # Measurement
    # ==================================================

    def measure_voltage(self, channel):
        with self._lock:
            self.select_channel(channel)
            return float(self.query("MEAS:VOLT?"))

    def measure_currents(self):
        """Return measured output currents for CH1, CH2 and CH3 in amperes."""
        with self._lock:
            response = self.query("MEAS:CURR:ALL?")
        values = [value.strip() for value in response.split(",")]
        if len(values) != 3:
            raise RuntimeError(
                f"Invalid current measurement response: expected 3 values, got {response!r}"
            )
        try:
            currents = [float(value) for value in values]
        except ValueError as exc:
            raise RuntimeError(
                f"Invalid current measurement response: {response!r}"
            ) from exc
        if not all(math.isfinite(current) for current in currents):
            raise RuntimeError(f"Non-finite current measurement response: {response!r}")
        return dict(zip((self.CH_VIN, self.CH_VCAP, self.CH_VEXT), currents))

    # ==================================================
    # Wait / Ramp
    # ==================================================

    def _wait_voltage(self, channel, target, tolerance=0.05, timeout=10,
                     overshoot_margin=None, stable_time=1.0,
                     stop_event: threading.Event | None = None):
        if overshoot_margin is None:
            overshoot_margin = self.OVERSHOOT_MARGIN
        start = time.time()
        stable_start = None
        overshoot_limit = target + overshoot_margin
        while True:
            if stop_event is not None and stop_event.is_set():
                raise InterruptedError("Voltage ramp stopped by user")
            actual = self.measure_voltage(channel)
            if actual > overshoot_limit:
                raise RuntimeError(
                    f"Overshoot! CH{channel} "
                    f"Target={target}V Actual={actual:.3f}V "
                    f"(limit={overshoot_limit}V)"
                )
            if abs(actual - target) <= tolerance:
                if stable_start is None:
                    stable_start = time.time()
                elif time.time() - stable_start >= stable_time:
                    return actual
            else:
                stable_start = None
            if time.time() - start > timeout:
                raise TimeoutError(
                    f"Voltage timeout CH{channel} "
                    f"Target={target}V Actual={actual:.3f}V"
                )
            time.sleep(0.1)

    def ramp_voltage(self, channel, target, step=1.0, tolerance=0.05,
                     timeout=10, stable_time=0.3, reset_before=False,
                     step_interval=1.0, ensure_output=True,
                     stop_event: threading.Event | None = None):
        """Ramp in 1 V / 1 s steps by default, waiting longer if not stable.

        Each step, including the final one, occupies at least step_interval
        seconds so consecutive phases cannot shorten the voltage-step interval.
        The final voltage increment is clipped to the target.
        stop_event interrupts the ramp without changing its current setpoint.
        """
        if step <= 0:
            raise ValueError("step must be > 0")
        with self._lock:
            if stop_event is not None and stop_event.is_set():
                raise InterruptedError("Voltage ramp stopped by user")
            if ensure_output:
                self._output_on(channel)
            if reset_before:
                self._set_voltage(channel, 0.0)
                current = 0.0
            else:
                current = self._get_voltage_setpoint(channel)
        if reset_before:
            self._wait_voltage(channel, 0.0, tolerance=0.1, timeout=timeout,
                              stable_time=stable_time,
                              overshoot_margin=self.OVERSHOOT_DISABLED,
                              stop_event=stop_event)
        if abs(target - current) <= tolerance:
            return self._wait_voltage(channel, target, tolerance, timeout,
                                     stable_time=stable_time, stop_event=stop_event)
        direction = 1 if target > current else -1
        down = direction < 0
        v = current
        while True:
            if stop_event is not None and stop_event.is_set():
                raise InterruptedError("Voltage ramp stopped by user")
            v += direction * step
            if (direction > 0 and v >= target) or \
               (direction < 0 and v <= target):
                v = target
            with self._lock:
                previous_step = self._last_voltage_set.get(channel)
            if previous_step is not None:
                remain = step_interval - (time.monotonic() - previous_step)
                if remain > 0:
                    if stop_event is None:
                        time.sleep(remain)
                    elif stop_event.wait(remain):
                        raise InterruptedError("Voltage ramp stopped by user")
            with self._lock:
                if stop_event is not None and stop_event.is_set():
                    raise InterruptedError("Voltage ramp stopped by user")
                t_step = time.monotonic()
                self._set_voltage(channel, round(v, 3))
            self._wait_voltage(channel, v, tolerance, timeout,
                              stable_time=stable_time,
                              overshoot_margin=self.OVERSHOOT_DISABLED if down else None,
                              stop_event=stop_event)
            remain = step_interval - (time.monotonic() - t_step)
            if remain > 0:
                if stop_event is None:
                    time.sleep(remain)
                elif stop_event.wait(remain):
                    raise InterruptedError("Voltage ramp stopped by user")
            if v == target:
                break
        return self.measure_voltage(channel)

    # ==================================================
    # Protection
    # ==================================================

    def configure_protection(self):
        self._clear_error_queue()

        ovp_vin = self.VIN_MAX + 1.0
        ovp_vcap = self.VCAP_MAX + 1.0
        ovp_vext = self.VEXT_MAX + 1.0

        ovp_ok = self.hw_ovp_supported
        if ovp_ok:
            try:
                for ch, val in [(self.CH_VIN, ovp_vin),
                                (self.CH_VCAP, ovp_vcap),
                                (self.CH_VEXT, ovp_vext)]:
                    self.select_channel(ch)
                    self.write(f"OVP:VAL {val}")
                    self._clear_error_queue()
            except Exception:
                ovp_ok = False
                self._clear_error_queue()

        if ovp_ok:
            print(
                f"[PSU] OVP thresholds attempted (not verified): "
                f"VIN={ovp_vin}V VCAP={ovp_vcap}V VEXT={ovp_vext}V"
            )
        else:
            print(
                f"[PSU] Hardware OVP not verified; software voltage setpoint limits: "
                f"VIN≤{self.VIN_MAX}V VCAP≤{self.VCAP_MAX}V VEXT≤{self.VEXT_MAX}V"
            )


CH_LABEL = {
    PowerController.CH_VIN: "VIN",
    PowerController.CH_VCAP: "VCAP",
    PowerController.CH_VEXT: "VEXT",
}

RAMP_STEP_V = 1.0
RAMP_STEP_INTERVAL_S = 1.0
MONITOR_INTERVAL_S = 1.0
CURRENT_MONITOR_INTERVAL_S = 0.1
CURRENT_TRIP_A = {
    PowerController.CH_VIN: 3.0,
    PowerController.CH_VCAP: 3.0,
    PowerController.CH_VEXT: 1.0,
}


class PowerWorker:
    """Background executor for PSU sequencing and telemetry."""

    def __init__(self, cfg, log_q, state_q, data_q, done_q):
        self.cfg = cfg
        self.log_q = log_q
        self.state_q = state_q
        self.data_q = data_q
        self.done_q = done_q
        self.phase_q = queue.Queue()

        self.stop_event = threading.Event()
        self.emergency_event = threading.Event()
        self.retry_powerdown = threading.Event()
        self._monitor_stop = threading.Event()
        self._monitor_thread: threading.Thread | None = None
        self._monitor_error: Exception | None = None
        self.psu = None
        self.set_voltage = {
            PowerController.CH_VIN: 0.0,
            PowerController.CH_VCAP: 0.0,
            PowerController.CH_VEXT: 0.0,
        }

    def log(self, text, tag="info"):
        stamp = dt.datetime.now().strftime("%H:%M:%S")
        self.log_q.put((stamp, text, tag))

    def state(self, text, color):
        self.state_q.put((text, color))

    def _check_stop(self, stage_name):
        if self._monitor_error is not None:
            raise RuntimeError(f"Monitoring failed: {self._monitor_error}") from self._monitor_error
        if self.stop_event.is_set():
            raise InterruptedError(f"Stopped by user during {stage_name}")

    def connect(self):
        self.log(
            f"Connecting PSU {self.cfg['port']} @ {self.cfg['baudrate']}bps ...",
            "section",
        )
        self.psu = PowerController(
            port=self.cfg["port"],
            baudrate=self.cfg["baudrate"],
            timeout=self.cfg["timeout"],
        )
        self.psu.connect()
        ident = self.psu.identify()
        self.log(f"Connected: {ident}", "ok")
        self.psu.configure_protection()
        self.log(
            "No custom current limits applied; *RST leaves PSU current limits at MAX. "
            "Software trip thresholds: VIN/VCAP >3A, VEXT >1A "
            "(best effort; no 100ms guarantee).",
            "warn",
        )
        self.psu.initialize_outputs()
        for channel in CH_LABEL:
            self._set_target(channel, 0.0)
        self.log("Outputs OFF, setpoints 0V; waiting for Phase1", "ok")

    def _start_monitoring(self):
        self._monitor_thread = threading.Thread(target=self._monitor_outputs, daemon=True)
        self._monitor_thread.start()

    def _stop_monitoring(self):
        self._monitor_stop.set()
        if self._monitor_thread is not None:
            self._monitor_thread.join()

    def _monitor_outputs(self):
        next_current_sample = time.monotonic()
        next_voltage_sample = next_current_sample
        try:
            while not self._monitor_stop.is_set():
                if self.emergency_event.is_set():
                    return
                try:
                    currents = self.psu.measure_currents()
                except Exception as exc:
                    self._monitor_error = exc
                    self.log(
                        f"Current monitoring failed: {exc}; requesting emergency output OFF.",
                        "error",
                    )
                    self.emergency_event.set()
                    self.stop_event.set()
                    return

                current_stamp = time.time()
                for channel, current in currents.items():
                    self.data_q.put(("current", channel, current, current_stamp))
                    threshold = CURRENT_TRIP_A[channel]
                    if current > threshold:
                        self.log(
                            f"OVERCURRENT {CH_LABEL[channel]}: "
                            f"{current:.3f}A > {threshold:.3f}A; requesting emergency output OFF.",
                            "alarm",
                        )
                        self.data_q.put(
                            ("overcurrent", channel, current, threshold, current_stamp)
                        )
                        self.emergency_event.set()
                        self.stop_event.set()
                        return

                now = time.monotonic()
                next_current_sample += CURRENT_MONITOR_INTERVAL_S
                if now >= next_voltage_sample:
                    for channel in CH_LABEL:
                        if self._monitor_stop.is_set() or self.emergency_event.is_set():
                            return
                        # The ramp checks voltage at its own endpoint; the GUI
                        # target still describes the previous completed phase.
                        self._measure_and_publish(channel, check_alarm=False)
                    next_voltage_sample = time.monotonic() + MONITOR_INTERVAL_S

                remaining = min(next_current_sample, next_voltage_sample) - time.monotonic()
                if remaining > 0:
                    self._monitor_stop.wait(remaining)
                else:
                    next_current_sample = time.monotonic()
        except Exception as exc:
            self._monitor_error = exc
            self.log(f"Voltage monitoring failed: {exc}", "error")
            self.stop_event.set()

    def _set_target(self, channel, value):
        self.set_voltage[channel] = float(value)

    def _measure_and_publish(self, channel, check_alarm=True):
        voltage = self.psu.measure_voltage(channel)
        now = time.time()
        self.data_q.put(("actual", channel, voltage, now))

        diff = abs(voltage - self.set_voltage[channel])
        if check_alarm and self.set_voltage[channel] >= 0.5 and diff > self.cfg["alarm_threshold"]:
            self.log(
                f"ALARM {CH_LABEL[channel]}: set={self.set_voltage[channel]:.3f}V "
                f"actual={voltage:.3f}V diff={diff:.3f}V",
                "alarm",
            )
            self.data_q.put(("alarm", channel, self.set_voltage[channel], voltage, now))
            self.stop_event.set()
        return voltage

    def _ramp_single(self, channel, target, step, stable_time, step_interval, reset_before, stage_name):
        self._check_stop(stage_name)
        label = CH_LABEL[channel]
        self.log(f"{stage_name}: {label} -> {target:.3f}V", "section")

        self.psu.ramp_voltage(
            channel,
            target,
            step=step,
            stable_time=stable_time,
            step_interval=step_interval,
            reset_before=reset_before,
            ensure_output=True,
            stop_event=self.stop_event,
        )

        self._set_target(channel, target)
        v = self._measure_and_publish(channel)
        self.log(f"{label} reached {v:.3f}V", "ok")

    def _wait_for_phase(self, expected_phase):
        if expected_phase == 1:
            self.state("READY - PHASE1", "#238636")
        else:
            completed_phase = 3 if expected_phase is None else expected_phase - 1
            self.state(f"HOLDING - PHASE{completed_phase}", "#238636")
            self.log(f"Phase{completed_phase} complete; holding until next action", "ok")
        self.data_q.put(("phase_ready", expected_phase))
        next_sample = time.monotonic()
        while True:
            self._check_stop("waiting for phase")
            if time.monotonic() >= next_sample:
                for channel in CH_LABEL:
                    self._measure_and_publish(channel)
                self._check_stop("holding")
                next_sample = time.monotonic() + MONITOR_INTERVAL_S
            try:
                phase = self.phase_q.get(timeout=0.2)
            except queue.Empty:
                continue
            self._check_stop("starting phase")
            if expected_phase is None or phase != expected_phase:
                raise ValueError(f"Unexpected Phase{phase}; expected {expected_phase}")
            self.data_q.put(("phase_ready", None))
            return

    def _safe_powerdown(self):
        self.data_q.put(("phase_ready", None))
        self.state("SAFE POWER DOWN", "#d29922")
        if self.psu is None or not self.psu.is_connected:
            self.log("PSU disconnected; cannot confirm outputs OFF. Check manually.", "error")
            return False
        self.log("Power-down: VIN to 12V if above, then VCAP, VIN, VEXT to 0V", "section")

        try:
            vin = PowerController.CH_VIN
            vin_setpoint = self.psu._get_voltage_setpoint(vin)
            if vin_setpoint > self.cfg["vin_p2"]:
                self.log(f"Power-down: VIN -> {self.cfg['vin_p2']:.3f}V", "section")
                self.psu.ramp_voltage(
                    vin, self.cfg["vin_p2"], step=RAMP_STEP_V,
                    stable_time=self.cfg["stable_off"],
                    step_interval=RAMP_STEP_INTERVAL_S, ensure_output=False,
                    stop_event=self.emergency_event,
                )
                self._set_target(vin, self.cfg["vin_p2"])
                self._measure_and_publish(vin)
            for channel in (PowerController.CH_VCAP, vin, PowerController.CH_VEXT):
                self.log(f"Power-down: {CH_LABEL[channel]} -> 0.000V", "section")
                self.psu.ramp_voltage(
                    channel, 0.0, step=RAMP_STEP_V,
                    stable_time=self.cfg["stable_off"],
                    step_interval=RAMP_STEP_INTERVAL_S, ensure_output=False,
                    stop_event=self.emergency_event,
                )
                self._set_target(channel, 0.0)
                self._measure_and_publish(channel)
            for channel in CH_LABEL:
                self.psu._wait_voltage(
                    channel, 0.0, stable_time=self.cfg["stable_off"],
                    overshoot_margin=PowerController.OVERSHOOT_DISABLED,
                    stop_event=self.emergency_event,
                )
            for channel in CH_LABEL:
                if self.emergency_event.is_set():
                    raise InterruptedError("Emergency OFF requested")
                self.psu.output_off(channel)
            self.log("All channel outputs OFF", "ok")
            return True
        except Exception as exc:
            if self.emergency_event.is_set():
                return False
            self.log(f"Controlled power-down failed: {exc}", "error")
            self.log("Outputs may still be ON. Check PSU and retry STOP.", "error")
            return False

    def _emergency_poweroff(self):
        self.state("EMERGENCY OFF", "#8b0000")
        if self.psu is None or not self.psu.is_connected:
            self.log("PSU disconnected; cannot confirm outputs OFF. Check manually.", "error")
            return False
        off_failed = False
        for channel in CH_LABEL:
            try:
                self.psu.output_off(channel)
            except Exception as exc:
                off_failed = True
                self.log(f"Emergency OFF failed for {CH_LABEL[channel]}: {exc}", "error")
        if off_failed:
            self.log("Cannot confirm all outputs OFF. Check PSU manually.", "error")
            return False
        self.log("Emergency OFF acknowledged for all channels; verify output voltages.", "warn")
        return True

    def _shutdown(self):
        self.stop_event.set()
        while True:
            if self.emergency_event.is_set():
                if self._emergency_poweroff():
                    return False
                self.emergency_event.clear()
            elif self._safe_powerdown():
                return True
            if self.emergency_event.is_set():
                continue
            self.state("POWER DOWN FAILED", "#8b0000")
            self.data_q.put(("powerdown_retry",))
            while not self.emergency_event.is_set():
                if self.retry_powerdown.wait(0.2):
                    self.retry_powerdown.clear()
                    break

    def _execute_phase(self, phase):
        self.state(f"POWER ON - PHASE{phase}", "#1f6feb")
        if phase == 1:
            self._ramp_single(
                PowerController.CH_VEXT, self.cfg["vext_on"],
                step=RAMP_STEP_V,
                stable_time=self.cfg["stable_on"],
                step_interval=RAMP_STEP_INTERVAL_S,
                reset_before=True, stage_name="Phase1",
            )
            self._ramp_single(
                PowerController.CH_VIN, self.cfg["vin_p1"],
                step=RAMP_STEP_V,
                stable_time=self.cfg["stable_on"],
                step_interval=RAMP_STEP_INTERVAL_S,
                reset_before=True, stage_name="Phase1",
            )
        elif phase == 2:
            self._ramp_single(
                PowerController.CH_VIN, self.cfg["vin_p2"],
                step=RAMP_STEP_V,
                stable_time=self.cfg["stable_on"],
                step_interval=RAMP_STEP_INTERVAL_S,
                reset_before=False, stage_name="Phase2",
            )
            self._ramp_single(
                PowerController.CH_VCAP, self.cfg["vcap_on"],
                step=RAMP_STEP_V,
                stable_time=self.cfg["stable_on"],
                step_interval=RAMP_STEP_INTERVAL_S,
                reset_before=True, stage_name="Phase2",
            )
        elif phase == 3:
            self._ramp_single(
                PowerController.CH_VIN,
                self.cfg["vin_p3"],
                step=RAMP_STEP_V,
                stable_time=self.cfg["stable_on"],
                step_interval=RAMP_STEP_INTERVAL_S,
                reset_before=False,
                stage_name="Phase3",
            )
        else:
            raise ValueError(f"Unknown phase: {phase}")
        self._check_stop(f"completing Phase{phase}")

    def run(self):
        failed = False
        try:
            self.state("CONNECTING", "#1f6feb")
            self.connect()
            self._check_stop("initialization")
            self._start_monitoring()
            for phase in (1, 2, 3):
                self._wait_for_phase(phase)
                self._execute_phase(phase)
            self._wait_for_phase(None)
        except InterruptedError as exc:
            if self.emergency_event.is_set():
                failed = True
                if self._monitor_error is not None:
                    self.log(
                        f"ERROR: Monitoring failed ({self._monitor_error}); emergency OFF requested.",
                        "error",
                    )
                else:
                    self.log(f"ERROR: {exc}; emergency OFF requested.", "error")
            elif self._monitor_error is not None:
                failed = True
                self.log(f"ERROR: Monitoring failed: {self._monitor_error}", "error")
            else:
                self.log(str(exc), "warn")
        except Exception as exc:
            failed = True
            self.log(f"ERROR: {exc}", "error")
        finally:
            if self.psu is not None and self.psu.is_connected:
                if not self._shutdown():
                    failed = True
            elif self.psu is not None:
                self.log("PSU disconnected; cannot confirm outputs OFF. Check manually.", "error")
                failed = True
            self._stop_monitoring()
            try:
                if self.psu is not None:
                    self.psu.disconnect()
            except Exception as exc:
                failed = True
                self.log(f"Disconnect failed: {exc}", "error")
            self.state("ERROR" if failed else "STOPPED", "#8b0000" if failed else "#238636")
            self.done_q.put(True)


class PowerGuiApp(tk.Tk):
    COLORS = {
        "bg": "#0d1117",
        "panel": "#161b22",
        "fg": "#e6edf3",
        "muted": "#8b949e",
        "blue": "#58a6ff",
        "green": "#3fb950",
        "yellow": "#d29922",
        "red": "#f85149",
        "vin": "#56cfe1",
        "vcap": "#ffb347",
        "vext": "#f5a97f",
        "grid": "#30363d",
    }

    def __init__(self):
        super().__init__()
        self.title("Power Supply Sequence Controller")
        self._init_window_size()
        self.minsize(980, 620)
        self.configure(bg=self.COLORS["bg"])

        self.log_q = queue.Queue()
        self.state_q = queue.Queue()
        self.data_q = queue.Queue()
        self.done_q = queue.Queue()

        self.worker = None
        self.running = False
        self.next_phase = None
        self.start_time = None

        self.variables = {}
        self.labels = {}

        self.actual_points = {
            PowerController.CH_VIN: [],
            PowerController.CH_VCAP: [],
            PowerController.CH_VEXT: [],
        }
        self.card_values = {
            channel: {"voltage": None, "current": None}
            for channel in CH_LABEL
        }

        self._build()
        self.after(100, self._poll)
        self.protocol("WM_DELETE_WINDOW", self._close)

    def _init_window_size(self):
        """Use screen-adaptive startup size to avoid clipped UI on small displays."""
        screen_w = max(800, int(self.winfo_screenwidth()))
        screen_h = max(600, int(self.winfo_screenheight()))

        if screen_w >= 1600 and screen_h >= 900:
            # Keep full-screen feel on large monitors.
            self.state("zoomed")
            return

        width = min(1360, max(980, int(screen_w * 0.96)))
        height = min(860, max(620, int(screen_h * 0.92)))
        x = max(0, (screen_w - width) // 2)
        y = max(0, (screen_h - height) // 2)
        self.geometry(f"{width}x{height}+{x}+{y}")

    def _build_scrollable_left(self, parent, width):
        """Create a fixed-width, vertically scrollable left settings panel."""
        outer = tk.Frame(parent, bg=self.COLORS["bg"], width=width)
        outer.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 8))
        outer.pack_propagate(False)

        canvas = tk.Canvas(outer, bg=self.COLORS["bg"], highlightthickness=0)
        scrollbar = tk.Scrollbar(outer, orient=tk.VERTICAL, command=canvas.yview)
        inner = tk.Frame(canvas, bg=self.COLORS["bg"])

        inner_window = canvas.create_window((0, 0), window=inner, anchor="nw")
        canvas.configure(yscrollcommand=scrollbar.set)

        def _on_inner_configure(event):
            canvas.configure(scrollregion=(0, 0, event.width, event.height))

        def _on_canvas_configure(event):
            canvas.itemconfigure(inner_window, width=event.width)

        def _on_mousewheel(event):
            # Windows reports wheel delta in units of 120.
            canvas.yview_scroll(int(-event.delta / 120), "units")

        inner.bind("<Configure>", _on_inner_configure)
        canvas.bind("<Configure>", _on_canvas_configure)
        canvas.bind("<MouseWheel>", _on_mousewheel)

        canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)

        return inner

    def _var(self, key, value):
        var = tk.StringVar(value=str(value))
        self.variables[key] = var
        return var

    def _add_entry(self, parent, row, label, key, default, values=None):
        c = self.COLORS
        tk.Label(parent, text=label, bg=c["panel"], fg=c["fg"], anchor="w").grid(
            row=row, column=0, sticky="w", padx=8, pady=5
        )
        if values:
            widget = ttk.Combobox(
                parent,
                textvariable=self._var(key, default),
                values=values,
                state="readonly",
                width=18,
            )
        else:
            widget = tk.Entry(
                parent,
                textvariable=self._var(key, default),
                bg="#21262d",
                fg=c["fg"],
                insertbackground=c["fg"],
                relief=tk.FLAT,
                width=20,
            )
        widget.grid(row=row, column=1, sticky="ew", padx=8, pady=5)
        return widget

    def _build(self):
        c = self.COLORS

        self.banner = tk.Frame(self, bg="#238636", height=62)
        self.banner.pack(fill=tk.X)
        self.banner.pack_propagate(False)

        self.status_label = tk.Label(
            self.banner,
            text="READY",
            bg="#238636",
            fg="white",
            font=("Consolas", 22, "bold"),
        )
        self.status_label.pack(side=tk.LEFT, padx=24)

        self.clock = tk.Label(
            self.banner,
            text="",
            bg="#238636",
            fg="white",
            font=("Consolas", 12),
        )
        self.clock.pack(side=tk.RIGHT, padx=24)
        self._clock()

        body = tk.Frame(self, bg=c["bg"])
        body.pack(fill=tk.BOTH, expand=True, padx=10, pady=10)

        left = self._build_scrollable_left(body, width=430)

        right = tk.Frame(body, bg=c["bg"])
        right.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        conn = tk.LabelFrame(left, text=" PSU Connection ", bg=c["panel"], fg=c["blue"])
        conn.pack(fill=tk.X, pady=(0, 8))

        ports = [p.device for p in list_ports.comports()] if SERIAL_PORT_ENUM_AVAILABLE else []
        default_port = "COM5" if "COM5" in ports else (ports[0] if ports else "COM5")

        self.port_box = self._add_entry(conn, 0, "COM port", "port", default_port, ports or ["COM3", "COM4", "COM5", "COM6"])
        self._add_entry(conn, 1, "Baud rate", "baudrate", "19200", ["9600", "19200", "38400", "57600", "115200"])
        self._add_entry(conn, 2, "Timeout (s)", "timeout", "1.0")

        tk.Button(
            conn,
            text="Refresh COM",
            command=self._refresh_ports,
            bg="#30363d",
            fg=c["fg"],
            relief=tk.FLAT,
        ).grid(row=3, column=0, columnspan=2, sticky="ew", padx=8, pady=4)

        self.test_connection_btn = tk.Button(
            conn,
            text="Test Connection",
            command=self._test_connection,
            bg="#1f6feb",
            fg="white",
            relief=tk.FLAT,
        )
        self.test_connection_btn.grid(row=4, column=0, columnspan=2, sticky="ew", padx=8, pady=(4, 7))

        conn.columnconfigure(1, weight=1)

        buttons = tk.Frame(left, bg=c["bg"])
        buttons.pack(fill=tk.X)

        tk.Label(
            buttons,
            text="PSU Channel Mapping\n" + "\n".join(
                f"CH{channel}: {label}" for channel, label in CH_LABEL.items()
            ),
            bg=c["panel"],
            fg=c["fg"],
            font=("Consolas", 11),
            justify=tk.LEFT,
            anchor="w",
            padx=8,
            pady=8,
        ).pack(fill=tk.X, pady=(0, 8))

        self.start_btn = tk.Button(
            buttons,
            text="START",
            command=self._start,
            bg="#238636",
            fg="white",
            font=("Consolas", 12, "bold"),
            relief=tk.FLAT,
        )
        self.start_btn.pack(fill=tk.X, ipady=8)

        self.phase_buttons = {}
        for phase in (1, 2, 3):
            button = tk.Button(
                buttons,
                text=f"Phase{phase}",
                command=lambda p=phase: self._request_phase(p),
                bg="#1f6feb",
                fg="white",
                font=("Consolas", 12, "bold"),
                relief=tk.FLAT,
                state=tk.DISABLED,
            )
            button.pack(fill=tk.X, ipady=6, pady=(6, 0))
            self.phase_buttons[phase] = button

        self.stop_btn = tk.Button(
            buttons,
            text="STOP",
            command=self._stop,
            bg="#da3633",
            fg="white",
            font=("Consolas", 12, "bold"),
            relief=tk.FLAT,
            state=tk.DISABLED,
        )
        self.stop_btn.pack(fill=tk.X, ipady=8, pady=(6, 0))

        cards = tk.Frame(right, bg=c["bg"])
        cards.pack(fill=tk.X, pady=(0, 8))

        channel_styles = [
            (PowerController.CH_VEXT, c["vext"]),
            (PowerController.CH_VIN, c["vin"]),
            (PowerController.CH_VCAP, c["vcap"]),
        ]
        for index, (channel, color) in enumerate(channel_styles):
            card = tk.Frame(cards, bg=c["panel"], highlightbackground=color, highlightthickness=2)
            pad = (0, 4) if index < 2 else (4, 0)
            card.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=pad)

            tk.Label(
                card,
                text=CH_LABEL[channel],
                bg=c["panel"],
                fg=color,
                font=("Consolas", 14, "bold"),
            ).pack(pady=(8, 2))

            label = tk.Label(
                card,
                text="V: -- V\nI: -- A",
                bg=c["panel"],
                fg=color,
                font=("Consolas", 12, "bold"),
            )
            label.pack(pady=(2, 10))
            self.labels[channel] = label

        log_frame = tk.LabelFrame(right, text=" Live Log ", bg=c["panel"], fg=c["blue"])
        log_frame.pack(fill=tk.X, pady=(0, 8))

        self.log_box = tk.Text(
            log_frame,
            height=12,
            bg="#0d1117",
            fg=c["fg"],
            font=("Consolas", 9),
            state=tk.DISABLED,
        )
        self.log_box.pack(fill=tk.BOTH, expand=True)

        for tag, color in [
            ("ok", c["green"]),
            ("warn", c["yellow"]),
            ("error", c["red"]),
            ("alarm", c["red"]),
            ("section", c["blue"]),
            ("detail", c["muted"]),
            ("info", c["fg"]),
        ]:
            self.log_box.tag_config(tag, foreground=color)

        chart_frame = tk.LabelFrame(right, text=" Voltage Trend ", bg=c["panel"], fg=c["blue"])
        chart_frame.pack(fill=tk.BOTH, expand=True)

        self.canvas = tk.Canvas(chart_frame, bg="#0d1117", highlightthickness=0)
        self.canvas.pack(fill=tk.BOTH, expand=True, padx=4, pady=4)
        self.canvas.bind("<Configure>", self._on_canvas_resize)

    def _refresh_ports(self):
        if not SERIAL_PORT_ENUM_AVAILABLE:
            messagebox.showwarning("Serial", "Port enumeration unavailable. Install pyserial.")
            return
        ports = [p.device for p in list_ports.comports()]
        self.port_box["values"] = ports
        if ports:
            self.variables["port"].set(ports[0])
        else:
            messagebox.showwarning("COM ports", "No COM ports found")

    def _test_connection(self):
        if self.running:
            messagebox.showwarning("Running", "Stop the active session before testing the connection.")
            return
        psu = None
        try:
            cfg = self._cfg()
            psu = PowerController(port=cfg["port"], baudrate=cfg["baudrate"], timeout=cfg["timeout"])
            psu.connect()
            ident = psu.identify()
            vin = psu.measure_voltage(PowerController.CH_VIN)
            vcap = psu.measure_voltage(PowerController.CH_VCAP)
            vext = psu.measure_voltage(PowerController.CH_VEXT)
            currents = psu.measure_currents()
            messagebox.showinfo(
                "Connection OK",
                f"Instrument: {ident}\n"
                f"Port: {cfg['port']} @ {cfg['baudrate']}bps\n"
                f"VIN={vin:.3f}V / {currents[PowerController.CH_VIN]:.3f}A\n"
                f"VCAP={vcap:.3f}V / {currents[PowerController.CH_VCAP]:.3f}A\n"
                f"VEXT={vext:.3f}V / {currents[PowerController.CH_VEXT]:.3f}A",
            )
        except Exception as exc:
            messagebox.showerror("Connection Failed", str(exc))
        finally:
            if psu is not None:
                psu.disconnect()

    def _cfg(self):
        v = self.variables

        cfg = {
            "port": v["port"].get().strip(),
            "baudrate": int(v["baudrate"].get()),
            "timeout": float(v["timeout"].get()),
            "vext_on": 5.0,
            "vin_p1": 8.0,
            "vin_p2": 12.0,
            "vin_p3": 17.0,
            "vcap_on": 35.0,
            "stable_on": 0.3,
            "stable_off": 0.2,
            "alarm_threshold": 0.5,
        }

        if not cfg["port"]:
            raise ValueError("COM port cannot be empty")
        if cfg["timeout"] <= 0:
            raise ValueError("Timeout must be > 0")
        if cfg["stable_on"] <= 0 or cfg["stable_off"] <= 0:
            raise ValueError("Stable time must be > 0")
        if cfg["alarm_threshold"] <= 0:
            raise ValueError("Alarm threshold must be > 0")

        if not (0 <= cfg["vext_on"] <= PowerController.VEXT_MAX):
            raise ValueError(f"VEXT target out of range 0~{PowerController.VEXT_MAX}V")
        if not (0 <= cfg["vcap_on"] <= PowerController.VCAP_MAX):
            raise ValueError(f"VCAP target out of range 0~{PowerController.VCAP_MAX}V")
        if not (0 <= cfg["vin_p1"] <= PowerController.VIN_MAX):
            raise ValueError(f"VIN phase1 out of range 0~{PowerController.VIN_MAX}V")
        if not (0 <= cfg["vin_p2"] <= PowerController.VIN_MAX):
            raise ValueError(f"VIN phase2 out of range 0~{PowerController.VIN_MAX}V")
        if not (0 <= cfg["vin_p3"] <= PowerController.VIN_MAX):
            raise ValueError(f"VIN phase3 out of range 0~{PowerController.VIN_MAX}V")

        if not (cfg["vin_p1"] <= cfg["vin_p2"] <= cfg["vin_p3"]):
            raise ValueError("VIN phase voltage order must satisfy phase1 <= phase2 <= phase3")

        return cfg

    def _start(self):
        if self.running:
            messagebox.showwarning("Running", "Stop the active session before starting again.")
            return
        try:
            cfg = self._cfg()
        except Exception as exc:
            messagebox.showerror("Invalid configuration", str(exc))
            return

        summary = (
            f"Port: {cfg['port']} @ {cfg['baudrate']}bps\n"
            "START: initialize outputs OFF at 0V; wait for a phase button.\n"
            f"Phase1: VEXT -> {cfg['vext_on']}V, then VIN -> {cfg['vin_p1']}V\n"
            f"Phase2: VIN -> {cfg['vin_p2']}V, then VCAP -> {cfg['vcap_on']}V\n"
            f"Phase3: VIN -> {cfg['vin_p3']}V\n"
            "Execute phases in order; hold until the next action.\n"
            f"STOP: VIN -> {cfg['vin_p2']}V if above, then VCAP, VIN, VEXT -> 0V.\n"
            "Outputs turn OFF only after all channels reach 0V.\n"
            "If power-down fails, check the PSU and retry STOP.\n"
            "No custom current limit is applied; *RST sets the PSU current limit to MAX.\n"
            "Software trip: VIN/VCAP >3A, VEXT >1A (best effort; no 100ms guarantee).\n"
            "Independent hardware short-circuit protection is required.\n"
            "ON/OFF ramp: 1V steps, 1s interval.\n"
            "Stability checks may extend the ramp interval.\n"
            "Actual current sampling: every 100ms best effort; voltage every 1s.\n\n"
            "Start manual control session?"
        )
        if not messagebox.askyesno("Confirm", summary):
            return

        self.log_box.config(state=tk.NORMAL)
        self.log_box.delete("1.0", tk.END)
        self.log_box.config(state=tk.DISABLED)

        self.start_time = None
        self.actual_points = {
            PowerController.CH_VIN: [],
            PowerController.CH_VCAP: [],
            PowerController.CH_VEXT: [],
        }
        for channel in self.labels:
            self.card_values[channel] = {"voltage": None, "current": None}
            self._update_card(channel)
        self._draw()

        self.running = True
        self._set_phase_buttons(None)
        self.start_btn.config(state=tk.DISABLED)
        self.stop_btn.config(state=tk.NORMAL)
        self.stop_btn.config(text="STOP")
        self.test_connection_btn.config(state=tk.DISABLED)

        self.worker = PowerWorker(cfg, self.log_q, self.state_q, self.data_q, self.done_q)
        threading.Thread(target=self.worker.run, daemon=True).start()

    def _set_phase_buttons(self, next_phase):
        self.next_phase = next_phase
        for phase, button in self.phase_buttons.items():
            button.config(state=tk.NORMAL if self.running and phase == next_phase else tk.DISABLED)

    def _request_phase(self, phase):
        if (
            not self.running or self.worker is None
            or self.worker.stop_event.is_set() or phase != self.next_phase
        ):
            messagebox.showwarning("Phase unavailable", "Use START, then execute Phase1, Phase2 and Phase3 in order.")
            return
        self._set_phase_buttons(None)
        self.worker.phase_q.put(phase)

    def _stop(self):
        if self.worker is None:
            return
        retry = self.worker.stop_event.is_set()
        if messagebox.askyesno(
            "Retry STOP" if retry else "Stop",
            "Ramp VIN down to 12V if above, then ramp VCAP, VIN and VEXT to 0V in order before turning outputs OFF?",
        ):
            if retry:
                self.worker.retry_powerdown.set()
            else:
                self.worker.stop_event.set()
            self._set_phase_buttons(None)
            self.stop_btn.config(state=tk.DISABLED)

    def _poll(self):
        try:
            while True:
                text, color = self.state_q.get_nowait()
                self.banner.config(bg=color)
                self.status_label.config(text=text, bg=color)
                self.clock.config(bg=color)
        except queue.Empty:
            pass

        try:
            while True:
                stamp, text, tag = self.log_q.get_nowait()
                self.log_box.config(state=tk.NORMAL)
                self.log_box.insert(tk.END, f"[{stamp}] {text}\n", tag)
                self.log_box.see(tk.END)
                self.log_box.config(state=tk.DISABLED)
        except queue.Empty:
            pass

        dirty = False
        try:
            while True:
                item = self.data_q.get_nowait()
                kind = item[0]

                if kind == "phase_ready":
                    next_phase = item[1]
                    if not self.running or self.worker is None or self.worker.stop_event.is_set():
                        next_phase = None
                    self._set_phase_buttons(next_phase)
                    continue

                if kind == "powerdown_retry":
                    self.stop_btn.config(text="RETRY STOP", state=tk.NORMAL)
                    continue

                if kind == "actual":
                    _, channel, voltage, stamp = item
                    if self.start_time is None:
                        self.start_time = stamp
                    elapsed = stamp - self.start_time
                    self.actual_points[channel].append((elapsed, voltage))
                    self.card_values[channel]["voltage"] = voltage
                    self._update_card(channel)

                elif kind == "current":
                    channel, current = item[1:3]
                    self.card_values[channel]["current"] = current
                    self._update_card(channel)

                elif kind in ("alarm", "overcurrent"):
                    _, channel, _, _, _ = item
                    self.banner.config(bg="#b62324")
                    label = "OVERCURRENT" if kind == "overcurrent" else "ALARM"
                    self.status_label.config(text=f"{label} {CH_LABEL[channel]}", bg="#b62324")
                    self.clock.config(bg="#b62324")

                dirty = True
        except queue.Empty:
            pass

        if dirty:
            self._draw()

        try:
            self.done_q.get_nowait()
            self.running = False
            self._set_phase_buttons(None)
            self.start_btn.config(state=tk.NORMAL)
            self.stop_btn.config(state=tk.DISABLED)
            self.test_connection_btn.config(state=tk.NORMAL)
        except queue.Empty:
            pass

        self.after(100, self._poll)

    def _update_card(self, channel):
        values = self.card_values[channel]
        voltage = "--" if values["voltage"] is None else f"{values['voltage']:.3f}"
        current = "--" if values["current"] is None else f"{values['current']:.3f}"
        self.labels[channel].config(text=f"V: {voltage} V\nI: {current} A")

    def _on_canvas_resize(self, event):
        if event.widget is self.canvas:
            self._draw()

    @staticmethod
    def _history_points_for_plot(
        points: list[tuple[float, float]], tmax: float, pixel_width: int
    ) -> list[tuple[float, float]]:
        if len(points) <= pixel_width:
            return points

        buckets: dict[int, list[int]] = {}
        for index, (stamp, voltage) in enumerate(points):
            column = min(pixel_width - 1, max(0, int(stamp / tmax * pixel_width)))
            if column not in buckets:
                # Indices of the first, minimum, maximum and last samples.
                buckets[column] = [index, index, index, index]
                continue
            bucket = buckets[column]
            if voltage < points[bucket[1]][1]:
                bucket[1] = index
            if voltage > points[bucket[2]][1]:
                bucket[2] = index
            bucket[3] = index

        indices = sorted({index for bucket in buckets.values() for index in bucket})
        return [points[index] for index in indices]

    def _draw(self):
        cv = self.canvas
        cv.delete("all")

        width, height = cv.winfo_width(), cv.winfo_height()
        if width < 100 or height < 100:
            return

        left, right, top, bottom = 55, 18, 18, 35
        plot_w, plot_h = width - left - right, height - top - bottom

        cv.create_rectangle(
            left,
            top,
            left + plot_w,
            top + plot_h,
            fill="#111827",
            outline="#30363d",
        )

        if not any(self.actual_points.values()):
            cv.create_text(width / 2, height / 2, text="Waiting for data", fill="#8b949e")
            return

        tmax = max(1.0, max(t for points in self.actual_points.values() for t, _ in points))
        vmax = max(1.0, max(v for points in self.actual_points.values() for _, v in points)) * 1.1
        raw_step = vmax / 10
        magnitude = 10 ** math.floor(math.log10(raw_step))
        tick_step = next(
            factor * magnitude for factor in (1, 2, 5, 10)
            if factor * magnitude >= raw_step
        )
        tick_count = math.ceil(vmax / tick_step)
        vmax = tick_count * tick_step

        def to_x(t):
            return left + t / tmax * plot_w

        def to_y(v):
            return top + plot_h - v / vmax * plot_h

        for n in range(tick_count + 1):
            value = (tick_count - n) * tick_step
            gy = to_y(value)
            cv.create_line(left, gy, left + plot_w, gy, fill="#30363d", dash=(3, 3))
            cv.create_text(left - 5, gy, text=f"{value:g}V", fill="#8b949e", anchor="e")

        def draw_line(points, color):
            if not points:
                return
            display_points = self._history_points_for_plot(points, tmax, plot_w)
            coords = [c for p in display_points for c in (to_x(p[0]), to_y(p[1]))]
            if len(display_points) >= 2:
                cv.create_line(*coords, fill=color, width=2)
            for x, y in zip(coords[::2], coords[1::2]):
                cv.create_oval(x - 3, y - 3, x + 3, y + 3, fill=color, outline=color)

        draw_line(self.actual_points[PowerController.CH_VIN], self.COLORS["vin"])
        draw_line(self.actual_points[PowerController.CH_VCAP], self.COLORS["vcap"])
        draw_line(self.actual_points[PowerController.CH_VEXT], self.COLORS["vext"])

        cv.create_text(left + 8, top + 8, text="VIN actual", fill=self.COLORS["vin"], anchor="nw")
        cv.create_text(left + 130, top + 8, text="VCAP actual", fill=self.COLORS["vcap"], anchor="nw")
        cv.create_text(left + 265, top + 8, text="VEXT actual", fill=self.COLORS["vext"], anchor="nw")

    def _clock(self):
        self.clock.config(text=dt.datetime.now().strftime("%Y-%m-%d %H:%M:%S"))
        self.after(1000, self._clock)

    def _close(self):
        if self.running:
            messagebox.showwarning("Running", "Stop sequence and wait for controlled power-down before closing.")
            return
        self.destroy()


if __name__ == "__main__":
    PowerGuiApp().mainloop()
