"""The single public facade used for every Linkerbot hand model."""

from __future__ import annotations

from collections.abc import Iterable
from dataclasses import replace
from time import monotonic

from ..capabilities.force import default_force_fields
from ..capabilities.types import CommandSemantic, TelemetrySemantic
from ..conversion.values import percent_to_raw_values, validate_command_values
from . import _readings as cached
from ._device_core import _coerce_timeout, _DeviceCore
from ._force import merge_force_samples
from ._force_names import FORCE_FIELDS, validate_force_field
from ._projections import (
    project_force,
    project_sample,
    project_validated_angles,
    project_validated_temperatures,
    validate_formats,
    validate_temperature_formats,
)
from .can_configuration import CANConfiguration, bitrate_code, validate_can_id
from .commands import CommandHandle
from .device_info import DeviceInfo
from .enums import SampleProjection
from .errors import (
    DeviceNotReadyError,
    TimeoutError,
    UnsupportedFirmwareError,
    UnsupportedOperationError,
    ValidationError,
)
from .readings import (
    AngleSample,
    ConfiguredAccelerationSample,
    ConfiguredAngleSample,
    ConfiguredSpeedSample,
    ConfiguredTorqueSample,
    CurrentLimitSample,
    CurrentSample,
    FaultSample,
    ForceSample,
    MeasuredSpeedSample,
    MotionTimeSample,
    NormalForceResultantSample,
    PositionKdSample,
    PositionKpSample,
    RawNumber,
    TemperatureLimitSample,
    TemperatureSample,
    TorqueKdSample,
    TorqueLimitSample,
    TorqueSample,
    VoltageLimitSample,
    VoltageSample,
)
from .sensor_info import SensorInfo
from .snapshot import HandSnapshot
from .stall import (
    LimitCompensationSample,
    StallDetectionTimeSample,
    StallHoldCurrentSample,
    StallHoldTorqueSample,
    StallThresholdSample,
)


class HandDevice(_DeviceCore):
    """Unified non-blocking control and typed state access for one hand.

    Construction only validates configuration and creates immutable in-memory
    state. It does not open a transport, start a thread, query a device, or
    submit motion. Call :meth:`open` explicitly before any device operation.
    """

    def open(self) -> HandDevice:
        """Open and verify the configured device; repeated calls are no-ops."""

        super().open()
        return self

    def wait_for_snapshot(
        self,
        previous: HandSnapshot,
        timeout: float,
        *,
        wake_on_command_feedback: bool = True,
    ) -> HandSnapshot:
        """Wait for cached state to change, returning the cache again on timeout.

        This method never sends a device request. It is intended for a dedicated
        consumer thread that wants change-driven state delivery. Command and ROS
        callbacks should continue to use the non-blocking :meth:`get_snapshot`.
        Set ``wake_on_command_feedback=False`` when command feedback is retained
        in the cache but must not drive this consumer's publication loop.
        """

        if not isinstance(wake_on_command_feedback, bool):
            raise ValidationError("wake_on_command_feedback must be bool")
        return self._wait_for_snapshot(
            previous,
            timeout,
            wake_on_command_feedback=wake_on_command_feedback,
        )

    def set_angles(self, values: Iterable[RawNumber]) -> CommandHandle:
        """Submit exact protocol angle values without direction conversion."""

        return self._submit_raw(CommandSemantic.ANGLES, values, operation="set_angles")

    def set_percent_angles(self, values: Iterable[RawNumber]) -> CommandHandle:
        """Submit strict ``0..100`` angles using fixed capability mappings."""

        return self._submit_percent(
            CommandSemantic.ANGLES,
            values,
            operation="set_percent_angles",
        )

    def force_set_angles(
        self, values: Iterable[RawNumber], *, percent: bool = False
    ) -> CommandHandle:
        """Clear all joint faults once, then send one validated angle target.

        The clear response gates the angle write, without a fault recheck or
        retry. An ACK confirms protocol delivery, not that a fault disappeared
        or the hand reached its target. Values are raw unless percent=True.
        """
        operation = "force_set_angles"
        profile = self._get_profile()
        angles = profile.command(CommandSemantic.ANGLES)
        if not profile.operations.force_set_angles or angles is None:
            self._raise_unsupported(operation)
        if not isinstance(percent, bool):
            raise ValidationError("percent must be bool")
        normalized = (
            percent_to_raw_values(
                values, angles, operation=operation, model=profile.model
            )
            if percent
            else validate_command_values(values, angles, label="angles")
        )
        return self._require_runtime(operation).operate(operation, values=normalized)

    def get_angles(
        self, timeout: float, *, formats: Iterable[str] = ("raw",)
    ) -> AngleSample:
        """Read raw angles, optionally adding percent/rad from this same reply.

        Missing mappings are rejected before sending a request. Unrequested
        representations remain None and are omitted by sample.to_dict().
        """
        capabilities = self._get_profile()
        selected = validate_formats(formats, capabilities)
        source = self._read_cached(
            TelemetrySemantic.ANGLES,
            timeout,
            cached.AngleSample,
            operation="get_angles",
        )
        current = self._get_profile()
        if current.joints is not capabilities.joints:
            selected = validate_formats(selected, current)
            if current.joints != capabilities.joints and any(
                name in selected for name in ("percent", "rad")
            ):
                raise DeviceNotReadyError(
                    "joint mappings changed during angle read; retry the request",
                    operation="get_angles",
                    model=current.model,
                    generation=source.meta.connection_generation,
                )
        capabilities = current
        return project_validated_angles(source, capabilities, selected)

    def set_speeds(self, values: Iterable[RawNumber]) -> CommandHandle:
        """Submit exact configured-speed protocol values."""

        return self._submit_raw(CommandSemantic.SPEEDS, values, operation="set_speeds")

    def get_speeds(self, timeout: float) -> MeasuredSpeedSample:
        """Actively read device-measured speed protocol values."""

        return self._read(
            TelemetrySemantic.MEASURED_SPEEDS,
            timeout,
            MeasuredSpeedSample,
            operation="get_speeds",
        )

    def get_configured_angles(self, timeout: float) -> ConfiguredAngleSample:
        """Read device position targets where supported, not measured angles."""
        return self._read(
            TelemetrySemantic.CONFIGURED_ANGLES,
            timeout,
            ConfiguredAngleSample,
            operation="get_configured_angles",
        )

    def get_configured_torques(self, timeout: float) -> ConfiguredTorqueSample:
        """Read device torque targets where supported, not measured torque."""
        return self._read(
            TelemetrySemantic.CONFIGURED_TORQUES,
            timeout,
            ConfiguredTorqueSample,
            operation="get_configured_torques",
        )

    def set_stall_hold_torques(self, values: Iterable[RawNumber]) -> CommandHandle:
        """Set L6 RS485 raw output torque after a detected stall (not current)."""
        return self._submit_raw(
            CommandSemantic.STALL_HOLD_TORQUES,
            values,
            operation="set_stall_hold_torques",
        )

    def get_stall_hold_torques(self, timeout: float) -> StallHoldTorqueSample:
        """Read configured raw output torques after a detected stall."""
        return self._read(
            TelemetrySemantic.STALL_HOLD_TORQUES,
            timeout,
            StallHoldTorqueSample,
            operation="get_stall_hold_torques",
        )

    def set_modbus_baudrate(self, baudrate: int, timeout: float = 1.0) -> None:
        """Raise UnsupportedOperationError; device baudrate changes are unsupported."""
        self._raise_unsupported("set_modbus_baudrate")

    def get_configured_speeds(self, timeout: float) -> ConfiguredSpeedSample:
        """Read device configuration or the explicit command-cache sample."""

        return self._read(
            TelemetrySemantic.CONFIGURED_SPEEDS,
            timeout,
            ConfiguredSpeedSample,
            operation="get_configured_speeds",
        )

    def set_accelerations(self, values: Iterable[RawNumber]) -> CommandHandle:
        """Submit exact configured-acceleration protocol values."""

        return self._submit_raw(
            CommandSemantic.ACCELERATIONS,
            values,
            operation="set_accelerations",
        )

    def get_configured_accelerations(
        self,
        timeout: float,
    ) -> ConfiguredAccelerationSample:
        """Read configured acceleration, or complete write responses on L20Lite.

        L20Lite has no active query: this returns the latest complete response
        from this connection, which may differ from the written target. Raises
        UnsupportedOperationError until one exists.
        """

        return self._read(
            TelemetrySemantic.CONFIGURED_ACCELERATIONS,
            timeout,
            ConfiguredAccelerationSample,
            operation="get_configured_accelerations",
        )

    def set_current_limits(self, values: Iterable[RawNumber]) -> CommandHandle:
        """Submit exact current-limit values without physical conversion."""

        return self._submit_raw(
            CommandSemantic.CURRENT_LIMITS,
            values,
            operation="set_current_limits",
        )

    def get_current_limits(self, timeout: float) -> CurrentLimitSample:
        """Read current limits, or the latest complete write echo when declared."""

        return self._read(
            TelemetrySemantic.CURRENT_LIMITS,
            timeout,
            CurrentLimitSample,
            operation="get_current_limits",
        )

    def set_voltage_limits(self, values: Iterable[RawNumber]) -> CommandHandle:
        """Submit exact voltage-limit protocol values where supported."""

        return self._submit_raw(
            CommandSemantic.VOLTAGE_LIMITS,
            values,
            operation="set_voltage_limits",
        )

    def get_voltage_limits(self, timeout: float) -> VoltageLimitSample:
        """Read configured voltage limits, separate from measured voltages."""

        return self._read(
            TelemetrySemantic.VOLTAGE_LIMITS,
            timeout,
            VoltageLimitSample,
            operation="get_voltage_limits",
        )

    def set_temperature_limits(self, values: Iterable[RawNumber]) -> CommandHandle:
        """Submit exact temperature-limit protocol values where supported."""

        return self._submit_raw(
            CommandSemantic.TEMPERATURE_LIMITS,
            values,
            operation="set_temperature_limits",
        )

    def get_temperature_limits(self, timeout: float) -> TemperatureLimitSample:
        """Read raw temperature limits without measured-temperature conversion."""

        return self._read(
            TelemetrySemantic.TEMPERATURE_LIMITS,
            timeout,
            TemperatureLimitSample,
            operation="get_temperature_limits",
        )

    def set_torques_limits(self, values: Iterable[RawNumber]) -> CommandHandle:
        """Submit raw torque limits where the model declares support."""

        return self._submit_raw(
            CommandSemantic.TORQUES_LIMITS,
            values,
            operation="set_torques_limits",
        )

    def get_torques_limits(self, timeout: float) -> TorqueLimitSample:
        """Read raw torque limit settings (HOP MI 0x06, RTS=1)."""

        return self._read(
            TelemetrySemantic.TORQUES_LIMITS,
            timeout,
            TorqueLimitSample,
            operation="get_torques_limits",
        )

    def set_torques(self, values: Iterable[RawNumber]) -> CommandHandle:
        """Submit raw torque output where the model declares torque control.

        L6 0x03: each zero selects position mode; 1..255 selects torque mode
        and its output. These are protocol counts, not calibrated N*m. Writes
        use FIFO and mode-settling intervals. Replies may contain the previous
        value; use get_torques() for a fresh device query.
        """

        return self._submit_raw(
            CommandSemantic.TORQUES,
            values,
            operation="set_torques",
        )

    def get_torques(self, timeout: float) -> TorqueSample:
        """Query raw torque values with model-specific measurement semantics.

        Legacy L6 reads 0x03 output/mode; its physical torque is unverified.
        HOP L6/O6 read MI 0x06 actual values without selecting control mode.
        Consult the telemetry capability's device_measured and unit metadata
        before interpreting the raw values.
        """

        return self._read(
            TelemetrySemantic.TORQUES,
            timeout,
            TorqueSample,
            operation="get_torques",
        )

    def set_position_kp(self, values: Iterable[RawNumber]) -> CommandHandle:
        """Submit raw position Kp (L6: actual Kp = raw * 10; default raw 50)."""

        return self._submit_raw(
            CommandSemantic.POSITION_KP, values, operation="set_position_kp"
        )

    def get_position_kp(self, timeout: float) -> PositionKpSample:
        """Query raw position Kp without multiplying by its physical scale."""

        return self._read(
            TelemetrySemantic.POSITION_KP,
            timeout,
            PositionKpSample,
            operation="get_position_kp",
        )

    def set_position_kd(self, values: Iterable[RawNumber]) -> CommandHandle:
        """Submit raw position Kd (L6: default 21, recommended at most 40)."""

        return self._submit_raw(
            CommandSemantic.POSITION_KD, values, operation="set_position_kd"
        )

    def get_position_kd(self, timeout: float) -> PositionKdSample:
        """Query raw position-control Kd."""

        return self._read(
            TelemetrySemantic.POSITION_KD,
            timeout,
            PositionKdSample,
            operation="get_position_kd",
        )

    def set_torque_kd(self, values: Iterable[RawNumber]) -> CommandHandle:
        """Submit raw torque-control Kd (L6: default 1, torque mode only)."""

        return self._submit_raw(
            CommandSemantic.TORQUE_KD, values, operation="set_torque_kd"
        )

    def get_torque_kd(self, timeout: float) -> TorqueKdSample:
        """Query raw torque-control Kd."""

        return self._read(
            TelemetrySemantic.TORQUE_KD,
            timeout,
            TorqueKdSample,
            operation="get_torque_kd",
        )

    def get_currents(self, timeout: float) -> CurrentSample:
        """Actively read current protocol values without unit conversion."""

        return self._read(
            TelemetrySemantic.CURRENTS,
            timeout,
            CurrentSample,
            operation="get_currents",
        )

    def get_temperatures(
        self, timeout: float, *, formats: Iterable[str] = ("raw",)
    ) -> TemperatureSample:
        """Read raw temperatures with units; optionally add ``fahrenheit``.

        Celsius raw remains unchanged. Unsupported units and invalid formats
        fail before a request is sent. Conversion reuses the same device reply.
        """
        selected = validate_temperature_formats(formats, self._get_profile())
        source = self._read_cached(
            TelemetrySemantic.TEMPERATURES,
            timeout,
            cached._RawVectorSample,
            operation="get_temperatures",
        )
        capabilities = self._get_profile()
        selected = validate_temperature_formats(selected, capabilities)
        return project_validated_temperatures(source, capabilities, selected)

    def get_force(self, *fields: str, timeout: float = 1.0) -> ForceSample:
        """Read tactile quantities; descriptor streams default to all available fields.

        Independent legacy streams retain the ``fn`` + ``fns`` default.
        Known absent automatic fields are skipped. Explicit absent fields raise.
        Shared native streams are queried once; only selected fields are returned.
        Descriptor-based sensors also support xyz/xs/ys/zs/t when provided.
        xyz retains triples per point; xs/ys/zs are axis resultants, and t is
        sensor temperature in degrees C. No Fn/FnS values are synthesized.
        ``timeout`` covers queueing and all reads; a failed read raises without
        returning a partial aggregate. A complete round is not a hardware latch.
        """
        deadline = monotonic() + _coerce_timeout(timeout)
        for name in fields:
            validate_force_field(name)
        capabilities = self._get_profile()
        requested = tuple(dict.fromkeys(fields or default_force_fields(capabilities)))
        available_fields = {field.name: field for field in capabilities.force_fields}
        queries: dict[TelemetrySemantic, None] = {}
        for name in requested:
            field = available_fields[name]
            if field.supported is False:
                if fields:
                    error_type = (
                        UnsupportedFirmwareError
                        if field.query_channel
                        in capabilities.firmware_unsupported_telemetry
                        else UnsupportedOperationError
                    )
                    raise error_type(
                        f"{capabilities.model} does not support get_force field {name}",
                        operation="get_force",
                        model=capabilities.model,
                    )
                continue
            if field.query_channel is not None:
                queries[field.query_channel] = None
        if not queries:
            if any(
                available_fields[name].query_channel
                in capabilities.firmware_unsupported_telemetry
                for name in requested
            ):
                raise UnsupportedFirmwareError(
                    "firmware does not support get_force requested fields",
                    operation="get_force",
                    model=capabilities.model,
                )
            self._raise_unsupported("get_force")
        result: cached.ForceSample | None = None
        for semantic in queries:
            remaining = deadline - monotonic()
            if remaining <= 0:
                raise TimeoutError(
                    "get_force total timeout expired",
                    operation="get_force",
                    model=capabilities.model,
                )
            sample = self._read_cached(
                semantic, remaining, cached.ForceSample, operation="get_force"
            )
            result = merge_force_samples(result, sample)
        assert result is not None
        if (
            self._require_runtime("get_force").get_snapshot().connection_generation
            != result.meta.connection_generation
        ):
            raise DeviceNotReadyError("force queries crossed a connection generation")
        if fields:
            missing = tuple(name for name in requested if result.field(name) is None)
            if missing:
                raise UnsupportedOperationError(
                    f"device sensors do not expose force fields: {', '.join(missing)}",
                    operation="get_force",
                    model=capabilities.model,
                )
        elif result.meta.valid and not any(
            result.field(name) is not None for name in requested
        ):
            raise UnsupportedOperationError(
                "device sensors do not expose any default force fields",
                operation="get_force",
                model=capabilities.model,
            )
        unsupported = set(result.unsupported_fields)
        unsupported.update(
            field.name
            for field in self._get_profile().force_fields
            if field.supported is False
        )
        unsupported.difference_update(field.name for field in result.fields)
        if not fields and requested == FORCE_FIELDS:
            requested = tuple(field.name for field in result.fields)
        unsupported_fields = tuple(name for name in FORCE_FIELDS if name in unsupported)
        if result.unsupported_fields != unsupported_fields:
            result = replace(result, unsupported_fields=unsupported_fields)
        view = project_force(
            result, selected=requested, capabilities=self._get_profile()
        )
        assert view is not None
        return view

    def get_normal_force_resultant(
        self,
        timeout: float,
    ) -> NormalForceResultantSample:
        """Read five descriptor-based fingertips and return raw ``FnS`` values."""

        operation = "get_normal_force_resultant"
        # The resultant comes from the descriptor tactile projection. Ask the
        # capability rather than the model name: a second model gaining
        # descriptor tactile must not require editing this method.
        force = self._get_profile().telemetry_channel(TelemetrySemantic.FORCE)
        if (
            force is None
            or force.payload_projection is not SampleProjection.TACTILE_DESCRIPTOR
        ):
            self._raise_unsupported(operation)
        source = cached.NormalForceResultantSample.from_force_sample(
            self._read_cached(
                TelemetrySemantic.FORCE,
                timeout,
                cached.ForceSample,
                operation=operation,
            )
        )
        return project_sample(source, self._get_profile())

    def get_faults(self, timeout: float) -> FaultSample:
        """Read decoded fault_statuses in joint order; raw codes stay private."""

        return self._read(
            TelemetrySemantic.FAULTS,
            timeout,
            FaultSample,
            operation="get_faults",
        )

    def get_voltages(self, timeout: float) -> VoltageSample:
        """Actively read voltage protocol values without conversion."""

        return self._read(
            TelemetrySemantic.VOLTAGES,
            timeout,
            VoltageSample,
            operation="get_voltages",
        )

    def set_motion_times(self, values: Iterable[RawNumber]) -> CommandHandle:
        """Submit exact configured motion-time protocol values."""

        return self._submit_raw(
            CommandSemantic.MOTION_TIMES,
            values,
            operation="set_motion_times",
        )

    def get_motion_times(self, timeout: float) -> MotionTimeSample:
        """Actively read configured motion-time protocol values."""

        return self._read(
            TelemetrySemantic.MOTION_TIMES,
            timeout,
            MotionTimeSample,
            operation="get_motion_times",
        )

    def get_sensor_info(self, timeout: float = 1.0) -> dict[str, SensorInfo]:
        """Return cached sensor information, discovering it once if necessary.

        Keys identify sensor slots (``thumb``, ``index``, etc.). This call never
        reads live force values. Classic protocols without type discovery report
        an unknown type and their verified fixed layout. Recovery clears caches.
        """
        return self._require_runtime("get_sensor_info").read_sensor_info(
            _coerce_timeout(timeout)
        )

    def get_device_info(self, timeout: float) -> DeviceInfo:
        """Actively refresh, verify, cache, and return device identity."""

        return self._read_device_info(timeout)

    def set_stall_detection_times(
        self,
        values: Iterable[RawNumber],
    ) -> CommandHandle:
        """Submit raw stall-detection-time configuration values."""

        return self._submit_raw(
            CommandSemantic.STALL_DETECTION_TIMES,
            values,
            operation="set_stall_detection_times",
        )

    def get_stall_detection_times(
        self,
        timeout: float,
    ) -> StallDetectionTimeSample:
        """Read raw stall time; L20Lite returns the last complete write response."""

        return self._read(
            TelemetrySemantic.STALL_DETECTION_TIMES,
            timeout,
            StallDetectionTimeSample,
            operation="get_stall_detection_times",
        )

    def set_stall_thresholds(
        self,
        values: Iterable[RawNumber],
    ) -> CommandHandle:
        """Submit raw stall-threshold configuration values."""

        return self._submit_raw(
            CommandSemantic.STALL_THRESHOLDS,
            values,
            operation="set_stall_thresholds",
        )

    def get_stall_thresholds(self, timeout: float) -> StallThresholdSample:
        """Read raw stall threshold; L20Lite returns the last complete response."""

        return self._read(
            TelemetrySemantic.STALL_THRESHOLDS,
            timeout,
            StallThresholdSample,
            operation="get_stall_thresholds",
        )

    def set_stall_hold_currents(
        self,
        values: Iterable[RawNumber],
    ) -> CommandHandle:
        """Submit raw current-maintained-after-stall values."""

        return self._submit_raw(
            CommandSemantic.STALL_HOLD_CURRENTS,
            values,
            operation="set_stall_hold_currents",
        )

    def get_stall_hold_currents(self, timeout: float) -> StallHoldCurrentSample:
        """Read raw hold current; L20Lite returns the last complete write response."""

        return self._read(
            TelemetrySemantic.STALL_HOLD_CURRENTS,
            timeout,
            StallHoldCurrentSample,
            operation="get_stall_hold_currents",
        )

    def set_limit_compensations(
        self,
        values: Iterable[RawNumber],
    ) -> CommandHandle:
        """Submit raw per-joint limit compensation with response validation."""

        return self._submit_raw(
            CommandSemantic.LIMIT_COMPENSATIONS,
            values,
            operation="set_limit_compensations",
        )

    def get_limit_compensations(self, timeout: float) -> LimitCompensationSample:
        """Actively read raw per-joint limit compensation values."""

        return self._read(
            TelemetrySemantic.LIMIT_COMPENSATIONS,
            timeout,
            LimitCompensationSample,
            operation="get_limit_compensations",
        )

    def get_can_configuration(self, timeout: float = 1.0) -> CANConfiguration:
        """Read the device-side CAN configuration of a supported HOP hand."""
        if not self._get_profile().operations.read_can_configuration:
            self._raise_unsupported("get_can_configuration")
        return self._require_runtime("get_can_configuration").read_can_configuration(
            _coerce_timeout(timeout)
        )

    def set_can_id(self, request_id: int, timeout: float = 1.0) -> None:
        """Send a new standard request ID, then close; stop polling first.

        Success means dispatched, not verified applied or persisted. Construct a
        new device with DeviceConfig(hop_request_id=...) to reconnect and verify.
        """
        validate_can_id(request_id)
        self._write_can_configuration(0, request_id.to_bytes(2, "little"), timeout)

    def set_can_brs(self, enabled: bool, timeout: float = 1.0) -> None:
        """Send device-side BRS on/off, then close; stop polling first."""
        if type(enabled) is not bool:
            raise ValidationError("enabled must be bool")
        self._write_can_configuration(7, bytes([int(enabled)]), timeout)

    def set_can_mode(self, mode: str, timeout: float = 1.0) -> None:
        """Dispatch an L6/O6/O30 HOP frame-mode write and close the connection.

        Stop polling first. Reconnect, verify identity and configuration, then
        call save_parameters() on the responding route to persist the setting.
        """
        if mode not in ("can", "can_fd"):
            raise ValidationError("mode must be can or can_fd")
        capabilities = self._get_profile()
        if (
            capabilities.model not in ("L6", "O6", "O30")
            or capabilities.protocol.value != "hop"
        ):
            self._raise_unsupported("set_can_mode")
        if mode == "can" and self.get_can_configuration(timeout).brs:
            raise ValidationError("disable BRS before selecting classic CAN")
        self._write_can_configuration(6, bytes([1 if mode == "can" else 2]), timeout)

    def set_can_bitrates(
        self,
        *,
        nominal_bitrate: int | None = None,
        data_bitrate: int | None = None,
        timeout: float = 1.0,
    ) -> None:
        """Send supported device bitrate codes, then close; stop polling first.

        Reconfigure the host adapter separately before reconnecting. If both
        values are provided they are written in one HOP frame.
        """
        if nominal_bitrate is None and data_bitrate is None:
            raise ValidationError("provide nominal_bitrate or data_bitrate")
        payload = b""
        if nominal_bitrate is not None:
            payload += bytes([bitrate_code(nominal_bitrate, data=False)])
        if data_bitrate is not None:
            payload += bytes([bitrate_code(data_bitrate, data=True)])
        self._write_can_configuration(
            8 if nominal_bitrate is not None else 9, payload, timeout
        )

    def _write_can_configuration(
        self, sub_index: int, payload: bytes, timeout: float
    ) -> None:
        timeout = _coerce_timeout(timeout)
        if not self._get_profile().operations.write_can_configuration:
            self._raise_unsupported("set_can_configuration")
        with self._transition_lock:
            self._require_runtime("set_can_configuration").write_can_configuration(
                sub_index, payload, timeout
            )

    def clear_faults(self) -> CommandHandle:
        """Submit one bounded discrete clear-fault operation."""

        return self._operate("clear_faults")

    def enable(self) -> CommandHandle:
        """Submit one bounded discrete device-enable operation."""

        return self._operate("enable")

    def disable(self) -> CommandHandle:
        """Submit one bounded discrete device-disable operation."""

        return self._operate("disable")

    def calibrate(self) -> CommandHandle:
        """Submit one bounded discrete device-calibration operation."""

        return self._operate("calibrate")

    def save_parameters(self) -> CommandHandle:
        """Persist supported device configuration in non-volatile storage."""

        return self._operate("save_parameters")


__all__ = ["HandDevice"]
