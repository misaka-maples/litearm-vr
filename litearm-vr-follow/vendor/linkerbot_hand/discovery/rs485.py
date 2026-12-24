"""Serial enumeration and immutable Modbus transport recipes; no probe writes."""

from __future__ import annotations

from functools import partial

from linkerbot_transport.modbus import ModbusRTUTransport
from linkerbot_transport.rs485 import SerialConfig

from ..api.enums import TransportKind
from ..api.errors import ValidationError
from .contracts import (
    DiscoveryChannel,
    DiscoveryConfig,
    DiscoveryEnumeration,
    TransportSpec,
)


class RS485DiscoverySource:
    """Enumerate pyserial ports or use explicitly selected paths (including aliases)."""

    def list_channels(self, config: DiscoveryConfig) -> tuple[DiscoveryChannel, ...]:
        return self.enumerate_channels(config).channels

    def enumerate_channels(self, config: DiscoveryConfig) -> DiscoveryEnumeration:
        ports = config.rs485.ports
        if ports is None:
            from serial.tools.list_ports import comports

            ports = tuple(sorted(port.device for port in comports()))
        channels = []
        identities: set[str] = set()
        for port in ports:
            serial = SerialConfig(port, baudrate=config.rs485.baudrate)
            if serial.port_identity in identities:
                continue
            identities.add(serial.port_identity)
            closed = ModbusRTUTransport(serial)
            name = f"rs485:{port}"
            recipe = TransportSpec(
                provider="rs485",
                channel=name,
                kind=TransportKind.RS485,
                nominal_bitrate=serial.baudrate,
                data_bitrate=None,
                factory=partial(ModbusRTUTransport, serial),
                connection_key=closed.pool_key,
            )
            channels.append(
                DiscoveryChannel(
                    provider="rs485",
                    name=name,
                    kind=TransportKind.RS485,
                    nominal_bitrate=serial.baudrate,
                    supports_classic=False,
                    supports_fd=False,
                    transport_specs=(recipe,),
                )
            )
        return DiscoveryEnumeration(tuple(channels))

    def create_transport(
        self, channel: DiscoveryChannel, wire_protocol: TransportKind
    ) -> object:
        if wire_protocol is not TransportKind.RS485:
            raise ValidationError("RS485 source requires RS485 wire protocol")
        for spec in channel.transport_specs:
            if spec.kind is wire_protocol:
                return spec.create_transport()
        raise ValidationError("RS485 channel has no transport recipe")
