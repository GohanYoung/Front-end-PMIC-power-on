import queue
import threading
import unittest
from unittest import mock

from gui.power_gui import CURRENT_TRIP_A, PowerController, PowerGuiApp, PowerWorker


class FakePSU:
    def __init__(self, voltages, currents=None):
        self.voltages = dict(voltages)
        self.currents = currents or {1: 0.0, 2: 0.0, 3: 0.0}
        self.events = []
        self.is_connected = True
        self.fail_ramp = False
        self.interrupt_target = None
        self.worker = None

    def _get_voltage_setpoint(self, channel):
        return self.voltages[channel]

    def measure_voltage(self, channel):
        return self.voltages[channel]

    def measure_currents(self):
        self.events.append(("measure_currents", dict(self.currents)))
        return dict(self.currents)

    def ramp_voltage(self, channel, target, **kwargs):
        self.events.append(("ramp", channel, target, kwargs))
        if self.fail_ramp:
            raise TimeoutError("simulated voltage timeout")
        if kwargs["ensure_output"] and (channel, target) == self.interrupt_target:
            self.voltages[channel] = min(target, 3.0)
            self.worker.stop_event.set()
            raise InterruptedError("simulated STOP during ramp")
        if kwargs["stop_event"].is_set():
            raise InterruptedError("emergency requested")
        self.voltages[channel] = target

    def _wait_voltage(self, channel, target, **kwargs):
        self.events.append(("verify", channel, target))
        if kwargs["stop_event"].is_set():
            raise InterruptedError("emergency requested")
        if self.voltages[channel] != target:
            raise TimeoutError("channel not at zero")

    def output_off(self, channel):
        self.events.append(("off", channel, dict(self.voltages)))

    def disconnect(self):
        self.is_connected = False


def make_worker(voltages, currents=None):
    cfg = {
        "vin_p1": 8.0, "vin_p2": 12.0, "vin_p3": 17.0,
        "vcap_on": 35.0, "vext_on": 5.0,
        "stable_on": 0.3, "stable_off": 0.2, "alarm_threshold": 0.5,
    }
    worker = PowerWorker(cfg, queue.Queue(), queue.Queue(), queue.Queue(), queue.Queue())
    worker.psu = FakePSU(voltages, currents)
    worker.psu.worker = worker
    return worker


class PowerDownTests(unittest.TestCase):
    def test_measure_currents_uses_all_channels_query_and_maps_values(self):
        controller = PowerController("fake")
        controller.query = mock.Mock(return_value="2.1, 0.4, 0.9")
        self.assertEqual(controller.measure_currents(), {1: 2.1, 2: 0.4, 3: 0.9})
        controller.query.assert_called_once_with("MEAS:CURR:ALL?")

    def test_measure_currents_rejects_bad_response(self):
        controller = PowerController("fake")
        for response in ("1.0,2.0", "1.0,nope,3.0", "1.0,nan,3.0"):
            with self.subTest(response=response):
                controller.query = mock.Mock(return_value=response)
                with self.assertRaises(RuntimeError):
                    controller.measure_currents()

    def test_configure_protection_does_not_set_current_setpoints(self):
        controller = PowerController("fake")
        controller._clear_error_queue = mock.Mock()
        controller.hw_ovp_supported = False
        controller.write = mock.Mock()
        with mock.patch("builtins.print"):
            controller.configure_protection()
        self.assertFalse(any("CURR " in call.args[0] for call in controller.write.call_args_list))

    def test_current_monitor_publishes_values_and_trips_at_configured_limits(self):
        worker = make_worker({1: 8.0, 2: 0.0, 3: 5.0})
        worker.psu.currents = {1: 0.25, 2: CURRENT_TRIP_A[2] + 0.01, 3: 0.0}
        worker.stop_event.set()
        worker._monitor_outputs()
        self.assertTrue(worker.emergency_event.is_set())
        self.assertTrue(worker.stop_event.is_set())
        self.assertEqual(
            worker.data_q.get_nowait(),
            ("current", 1, 0.25, mock.ANY),
        )
        self.assertEqual(worker.data_q.get_nowait()[0:4], ("current", 2, 3.01, mock.ANY))
        overcurrent = worker.data_q.get_nowait()
        self.assertEqual(overcurrent[:4], ("overcurrent", 2, 3.01, 3.0))
        self.assertEqual(worker.log_q.get_nowait()[1].split(":")[0], "OVERCURRENT VCAP")
        self.assertTrue(worker._emergency_poweroff())
        self.assertEqual(
            [event[1] for event in worker.psu.events if event[0] == "off"],
            [1, 2, 3],
        )
        self.assertFalse(any(event[0] == "ramp" for event in worker.psu.events))

    def test_current_monitor_does_not_trip_at_exact_threshold(self):
        worker = make_worker(
            {1: 0.0, 2: 0.0, 3: 0.0},
            currents=dict(CURRENT_TRIP_A),
        )

        def measure_once():
            worker._monitor_stop.set()
            return dict(CURRENT_TRIP_A)

        worker.psu.measure_currents = measure_once
        worker._monitor_outputs()
        self.assertFalse(worker.emergency_event.is_set())
        self.assertFalse(any(item[0] == "overcurrent" for item in list(worker.data_q.queue)))

    def test_current_monitor_failure_requests_emergency_off(self):
        worker = make_worker({1: 0.0, 2: 0.0, 3: 0.0})
        worker.psu.measure_currents = mock.Mock(side_effect=RuntimeError("bad response"))
        worker._monitor_outputs()
        self.assertTrue(worker.emergency_event.is_set())
        self.assertTrue(worker.stop_event.is_set())
        self.assertIsNotNone(worker._monitor_error)
        self.assertTrue(worker._emergency_poweroff())

    def test_run_automatically_cuts_all_outputs_after_current_trip(self):
        worker = make_worker({1: 8.0, 2: 0.0, 3: 5.0}, currents={1: 0.0, 2: 0.0, 3: 1.2})
        psu = worker.psu
        with mock.patch.object(worker, "connect"), \
             mock.patch.object(worker, "_start_monitoring", side_effect=worker._monitor_outputs), \
             mock.patch.object(worker, "_stop_monitoring"):
            worker.run()
        self.assertEqual(
            [event[1] for event in psu.events if event[0] == "off"],
            [1, 2, 3],
        )
        self.assertFalse(any(event[0] == "ramp" for event in psu.events))
        self.assertTrue(worker.done_q.get_nowait())

    def test_current_display_formats_voltage_and_current(self):
        label = mock.Mock()
        app = mock.MagicMock()
        app.card_values = {1: {"voltage": 8.1234, "current": 0.4567}}
        app.labels = {1: label}
        PowerGuiApp._update_card(app, 1)
        label.config.assert_called_once_with(text="V: 8.123 V\nI: 0.457 A")

    def test_channel_output_commands_target_only_selected_channel(self):
        controller = PowerController("fake")
        controller.write = mock.Mock()
        controller._check_error = mock.Mock()
        controller._output_on(3)
        controller.output_off(2)
        self.assertEqual(controller.write.call_args_list, [
            mock.call("INST:NSEL 3"),
            mock.call("CHAN:OUTP ON"),
            mock.call("INST:NSEL 2"),
            mock.call("CHAN:OUTP OFF"),
        ])
        self.assertEqual(controller._check_error.call_count, 2)

    def test_controlled_stop_from_each_phase_defers_off_until_all_zero(self):
        for vin, vcap, vext in [(8, 0, 5), (12, 35, 5), (17, 35, 5)]:
            with self.subTest(vin=vin):
                worker = make_worker({1: vin, 2: vcap, 3: vext})
                self.assertTrue(worker._safe_powerdown())
                ramps = [event for event in worker.psu.events if event[0] == "ramp"]
                expected = ([(1, 12.0)] if vin > 12 else []) + [
                    (2, 0.0), (1, 0.0), (3, 0.0),
                ]
                self.assertEqual([(r[1], r[2]) for r in ramps], expected)
                for event in ramps:
                    self.assertEqual(event[3]["step"], 1.0)
                    self.assertEqual(event[3]["step_interval"], 1.0)
                    self.assertFalse(event[3]["ensure_output"])
                    self.assertIs(event[3]["stop_event"], worker.emergency_event)
                offs = [event for event in worker.psu.events if event[0] == "off"]
                self.assertEqual(len(offs), 3)
                self.assertTrue(all(all(v == 0 for v in event[2].values()) for event in offs))
                self.assertGreater(
                    worker.psu.events.index(offs[0]),
                    max(i for i, event in enumerate(worker.psu.events) if event[0] == "verify"),
                )

    def test_failed_controlled_stop_does_not_send_off(self):
        worker = make_worker({1: 12, 2: 35, 3: 5})
        worker.psu.fail_ramp = True
        self.assertFalse(worker._safe_powerdown())
        self.assertFalse(any(event[0] == "off" for event in worker.psu.events))
        self.assertTrue(any("retry STOP" in item[1] for item in list(worker.log_q.queue)))

    def test_failed_final_zero_verification_does_not_send_off(self):
        worker = make_worker({1: 12, 2: 35, 3: 5})
        worker.psu._wait_voltage = mock.Mock(side_effect=TimeoutError("not zero"))
        self.assertFalse(worker._safe_powerdown())
        self.assertFalse(any(event[0] == "off" for event in worker.psu.events))

    def test_vin_timeout_after_vcap_ramp_does_not_turn_other_outputs_off(self):
        worker = make_worker({1: 12, 2: 35, 3: 5})
        original = worker.psu.ramp_voltage

        def fail_vin(channel, target, **kwargs):
            if channel == 1 and target == 0:
                raise TimeoutError("CH1 Target=11.0V Actual=0.0V")
            return original(channel, target, **kwargs)

        worker.psu.ramp_voltage = fail_vin
        self.assertFalse(worker._safe_powerdown())
        self.assertEqual(worker.psu.voltages, {1: 12, 2: 0.0, 3: 5})
        self.assertFalse(any(event[0] == "off" for event in worker.psu.events))

    def test_shutdown_waits_for_retry_after_failure(self):
        worker = make_worker({1: 12, 2: 35, 3: 5})
        worker.psu.fail_ramp = True
        result = []
        thread = threading.Thread(target=lambda: result.append(worker._shutdown()))
        thread.start()
        try:
            self.assertEqual(worker.data_q.get(timeout=2), ("phase_ready", None))
            self.assertEqual(worker.data_q.get(timeout=2), ("powerdown_retry",))
            self.assertTrue(thread.is_alive())
            self.assertTrue(worker.stop_event.is_set())
            self.assertFalse(any(event[0] == "off" for event in worker.psu.events))
            worker.psu.fail_ramp = False
            worker.retry_powerdown.set()
            thread.join(2)
            self.assertFalse(thread.is_alive())
            self.assertEqual(result, [True])
        finally:
            worker.emergency_event.set()
            thread.join(2)

    def test_emergency_interrupts_controlled_stop(self):
        worker = make_worker({1: 12, 2: 35, 3: 5})
        original = worker.psu.ramp_voltage

        def emergency_during_ramp(channel, target, **kwargs):
            worker.emergency_event.set()
            return original(channel, target, **kwargs)

        worker.psu.ramp_voltage = emergency_during_ramp
        self.assertFalse(worker._shutdown())
        offs = [event for event in worker.psu.events if event[0] == "off"]
        self.assertEqual(len(offs), 3)
        self.assertTrue(any(v != 0 for v in offs[0][2].values()))

    def test_emergency_can_be_requested_after_controlled_stop_fails(self):
        worker = make_worker({1: 12, 2: 35, 3: 5})
        worker.psu.fail_ramp = True
        result = []
        thread = threading.Thread(target=lambda: result.append(worker._shutdown()))
        thread.start()
        try:
            self.assertEqual(worker.data_q.get(timeout=2), ("phase_ready", None))
            self.assertEqual(worker.data_q.get(timeout=2), ("powerdown_retry",))
            worker.emergency_event.set()
            thread.join(2)
            self.assertFalse(thread.is_alive())
            self.assertEqual(result, [False])
            self.assertEqual(len([e for e in worker.psu.events if e[0] == "off"]), 3)
        finally:
            worker.emergency_event.set()
            thread.join(2)

    def test_stop_during_each_phase_runs_controlled_powerdown(self):
        for phase, target in [(1, (3, 5.0)), (2, (2, 35.0)), (3, (1, 17.0))]:
            with self.subTest(phase=phase):
                worker = make_worker({1: 0, 2: 0, 3: 0})
                worker.psu.interrupt_target = target
                psu = worker.psu
                for number in range(1, phase + 1):
                    worker.phase_q.put(number)
                with mock.patch.object(worker, "connect"), \
                     mock.patch.object(worker, "_start_monitoring"), \
                     mock.patch.object(worker, "_stop_monitoring"):
                    worker.run()
                ramps = [event for event in psu.events if event[0] == "ramp"]
                self.assertTrue(any(not event[3]["ensure_output"] for event in ramps))
                offs = [event for event in psu.events if event[0] == "off"]
                self.assertEqual(len(offs), 3)
                self.assertTrue(all(all(v == 0 for v in event[2].values()) for event in offs))

    def test_stop_while_holding_each_phase_runs_controlled_powerdown(self):
        for phases in (1, 2, 3):
            with self.subTest(phases=phases):
                worker = make_worker({1: 0, 2: 0, 3: 0})
                psu = worker.psu
                original_wait = worker._wait_for_phase

                def wait_then_stop(expected_phase):
                    if expected_phase == phases + 1 or (phases == 3 and expected_phase is None):
                        worker.stop_event.set()
                    original_wait(expected_phase)

                for number in range(1, phases + 1):
                    worker.phase_q.put(number)
                with mock.patch.object(worker, "connect"), \
                     mock.patch.object(worker, "_start_monitoring"), \
                     mock.patch.object(worker, "_stop_monitoring"), \
                     mock.patch.object(worker, "_wait_for_phase", side_effect=wait_then_stop):
                    worker.run()
                offs = [event for event in psu.events if event[0] == "off"]
                self.assertEqual(len(offs), 3)
                self.assertTrue(all(all(v == 0 for v in event[2].values()) for event in offs))

    def test_ramp_down_uses_one_volt_steps_at_least_one_second_apart(self):
        controller = PowerController("fake")
        clock = [0.0]
        setpoints = []

        def get_setpoint(channel):
            self.assertEqual(channel, 1)
            return 3.0

        def set_voltage(channel, voltage):
            self.assertEqual(channel, 1)
            setpoints.append((clock[0], voltage))

        def wait_voltage(*args, **kwargs):
            self.assertEqual(args[0], 1)
            self.assertIn("stable_time", kwargs)

        def measure_voltage(channel):
            self.assertEqual(channel, 1)
            return 0.0

        controller._get_voltage_setpoint = get_setpoint
        controller._set_voltage = set_voltage
        controller._wait_voltage = wait_voltage
        controller.measure_voltage = measure_voltage

        def advance(seconds):
            clock[0] += seconds

        with mock.patch("gui.power_gui.time.monotonic", side_effect=lambda: clock[0]), \
             mock.patch("gui.power_gui.time.sleep", side_effect=advance):
            controller.ramp_voltage(1, 0.0, ensure_output=False)
        self.assertEqual(setpoints, [(0.0, 2.0), (1.0, 1.0), (2.0, 0.0)])

    def test_interrupted_ramp_respects_previous_step_interval(self):
        controller = PowerController("fake")
        controller._last_voltage_set[1] = 0.0
        clock = [0.2]
        setpoints = []

        def get_setpoint(channel):
            self.assertEqual(channel, 1)
            return 2.0

        def set_voltage(channel, voltage):
            self.assertEqual(channel, 1)
            setpoints.append((clock[0], voltage))

        def wait_voltage(*args, **kwargs):
            self.assertEqual(args[0], 1)
            self.assertIn("stable_time", kwargs)

        def measure_voltage(channel):
            self.assertEqual(channel, 1)
            return 0.0

        controller._get_voltage_setpoint = get_setpoint
        controller._set_voltage = set_voltage
        controller._wait_voltage = wait_voltage
        controller.measure_voltage = measure_voltage

        def advance(seconds):
            clock[0] += seconds

        with mock.patch("gui.power_gui.time.monotonic", side_effect=lambda: clock[0]), \
             mock.patch("gui.power_gui.time.sleep", side_effect=advance):
            controller.ramp_voltage(1, 0.0, ensure_output=False)
        self.assertEqual(setpoints, [(1.0, 1.0), (2.0, 0.0)])


if __name__ == "__main__":
    unittest.main()
