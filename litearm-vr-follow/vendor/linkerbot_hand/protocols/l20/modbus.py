"""L20 V10/V11 documented Modbus register profile, separate from classic CAN."""

from __future__ import annotations

from dataclasses import replace

from linkerbot_transport.modbus import ModbusResponse

from ...api._device_info import DeviceInfo, VersionField
from ...api._readings import L20ModbusFaultStatus, SampleMeta
from ...api.errors import ProtocolError
from ...capabilities.types import CommandSemantic, DeviceCapabilities, TelemetrySemantic
from ..base import IdentityResult, ProtocolTransaction, ResponseProgress, SamplePayload
from ..modbus import (
    JointRegisterLayout,
    MatrixRegisterLayout,
    ModbusRegisterBackend,
    register_transaction,
)
from ..modbus.identity import product_identity, register_bytes
from .identity import L20_FACTORY_MODELS

# Same public 16-axis ordering as the CAN profile. Wire registers are group-major
# ROLL, YAW, ROOT1, ROOT2, ROOT3, TIP, with five fingers in each group.
# thumb_rotation is the wire YAW channel. The Modbus profile normalizes raw
# counts to percent; physical direction and radian calibration remain unverified.
L20_LAYOUT = JointRegisterLayout(
    30, (5, 0, 10, 25, 6, 11, 26, 7, 12, 27, 8, 13, 28, 9, 14, 29)
)
L20_MATRIX = MatrixRegisterLayout(198, 223, 96, size_address=199)


class L20ModbusBackend(ModbusRegisterBackend):
    def __init__(
        self,
        *,
        slave_id: int = 1,
        matrix_size: tuple[int, int] | None = None,
        response_timeout_s: float = 0.2,
        identity_timeout_s: float = 0.2,
    ) -> None:
        super().__init__(
            slave_id=slave_id,
            layout=L20_LAYOUT,
            command_addresses={
                CommandSemantic.ANGLES: 0,
                CommandSemantic.SPEEDS: 30,
                CommandSemantic.TORQUES: 60,
                CommandSemantic.TEMPERATURE_LIMITS: 120,
                CommandSemantic.CURRENT_LIMITS: 150,
            },
            telemetry_addresses={
                TelemetrySemantic.ANGLES: (0x04, 0),
                TelemetrySemantic.MEASURED_SPEEDS: (0x04, 30),
                TelemetrySemantic.CONFIGURED_SPEEDS: (0x03, 30),
                TelemetrySemantic.CONFIGURED_ANGLES: (0x03, 0),
                TelemetrySemantic.CONFIGURED_TORQUES: (0x03, 60),
                TelemetrySemantic.FAULTS: (0x04, 90),
                TelemetrySemantic.TEMPERATURES: (0x04, 120),
                TelemetrySemantic.TORQUES: (0x04, 60),
                TelemetrySemantic.TEMPERATURE_LIMITS: (0x03, 120),
                TelemetrySemantic.CURRENTS: (0x04, 150),
                TelemetrySemantic.CURRENT_LIMITS: (0x03, 150),
                TelemetrySemantic.FORCE_FNS: (0x04, 180),
                TelemetrySemantic.FORCE_FTS: (0x04, 185),
                TelemetrySemantic.FORCE_FDS: (0x04, 190),
                TelemetrySemantic.FORCE_PX: (0x04, 195),
            },
            response_timeout_s=response_timeout_s,
            telemetry_layouts={
                semantic: JointRegisterLayout(5, (0, 1, 2, 3, 4))
                for semantic in (
                    TelemetrySemantic.FORCE_FNS,
                    TelemetrySemantic.FORCE_FTS,
                    TelemetrySemantic.FORCE_FDS,
                    TelemetrySemantic.FORCE_PX,
                )
            },
        )
        self._matrix_size = matrix_size
        self._identity_timeout_s = identity_timeout_s

    def identity_transaction(
        self, capabilities: DeviceCapabilities
    ) -> ProtocolTransaction:
        # Versions remain opaque. Some deployed devices encode a classic
        # product code low-byte-first in the UID; unknown UID encodings stay raw.
        request = self.request(0x04, 200, 23, timeout_s=self._identity_timeout_s)

        def decode(response: ModbusResponse) -> ResponseProgress:
            return ResponseProgress(
                matched=True,
                complete=True,
                result=self.identity_from_registers(response.registers, capabilities),
            )

        return register_transaction(
            request, key=("identity", self.endpoint_id), decode=decode
        )

    def identity_from_registers(
        self, regs: tuple[int, ...], capabilities: DeviceCapabilities
    ) -> IdentityResult:
        """Decode the exact same identity evidence for explicit open and discovery."""
        if len(regs) != 23:
            raise ProtocolError("L20 identity requires registers 200..222")
        raw = register_bytes(regs)
        product = product_identity(
            regs[12:23], factory_models=L20_FACTORY_MODELS, side=capabilities.side
        )

        def version(start: int) -> VersionField:
            data = raw[start * 2 : (start + 2) * 2]
            return VersionField(raw=data, text="raw:" + data.hex())

        pcb, firmware, mechanical = version(0), version(2), version(4)
        profile = replace(
            capabilities,
            identity=replace(
                capabilities.identity,
                verified=product is not None,
                hardware_revision=pcb.text,
                firmware=firmware.text,
                mechanical_revision=mechanical.text,
                product_code=product.product_code if product else None,
                serial_number=product.serial_number if product else None,
                sensor_variant=product.sensor_variant if product else None,
                reported_side=product.side if product else None,
                supported_fields=tuple(
                    dict.fromkeys(
                        (
                            *capabilities.identity.supported_fields,
                            "serial_number",
                            "product_code",
                            "sensor_variant",
                            "reported_side",
                        )
                    )
                )
                if product
                else capabilities.identity.supported_fields,
            ),
        )
        info = DeviceInfo(
            model=profile.model,
            side=profile.side,
            serial_number=product.serial_number if product else None,
            pcb_version=pcb,
            firmware_version=firmware,
            mechanical_version=mechanical,
            product_code=product.product_code if product else None,
            sensor_variant=product.sensor_variant if product else None,
            raw_identity=raw,
            meta=SampleMeta.unavailable(),
            protocol_name="modbus_rtu",
            reported_side=product.side if product else None,
            identification_method="modbus_factory_uid:212..222" if product else None,
        )
        # Retain all UID words as reconnect evidence, even when recognized.
        # Blank/duplicate UIDs cannot distinguish replacement devices.
        uid = regs[12:23]
        fingerprint = ("modbus_rtu", self.endpoint_id, uid)
        return IdentityResult(
            profile, info, fingerprint, configured_identity=product is None
        )

    def baseline_semantics(
        self, capabilities: DeviceCapabilities
    ) -> tuple[TelemetrySemantic, ...]:
        return (TelemetrySemantic.ANGLES, TelemetrySemantic.FAULTS)

    def operation_transaction(
        self, operation: str, capabilities: DeviceCapabilities
    ) -> ProtocolTransaction:
        if operation == "clear_faults" and capabilities.operations.clear_faults:
            # Only actual actuator positions receive 1; reserved slots remain 0.
            request = self.request(0x10, 90, 30, L20_LAYOUT.encode((1,) * 16))
        else:
            return super().operation_transaction(operation, capabilities)
        return register_transaction(
            request, key=("operation", operation), acknowledged=True
        )

    def vector_payload(
        self,
        semantic: TelemetrySemantic,
        raw: tuple[int, ...],
        capabilities: DeviceCapabilities,
    ) -> SamplePayload:
        payload = super().vector_payload(semantic, raw, capabilities)
        if semantic is TelemetrySemantic.FAULTS:
            if any(value > 255 for value in raw):
                raise ProtocolError(
                    "L20 Modbus fault register exceeds the documented byte mask"
                )
            return replace(
                payload, fault_statuses=tuple(L20ModbusFaultStatus(v) for v in raw)
            )
        return payload

    def read_transaction(
        self,
        semantic: TelemetrySemantic,
        capabilities: DeviceCapabilities,
    ) -> ProtocolTransaction:
        if semantic is TelemetrySemantic.FORCE:
            return self.matrix_transaction(L20_MATRIX, size=self._matrix_size)
        return super().read_transaction(semantic, capabilities)
